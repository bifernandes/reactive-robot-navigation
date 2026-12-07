#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import Pose2D
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                        qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from reactive_nav.msg import SensorFrame

# Discretiza o lidar 2D (SICK LMS1xx, FOV real de 270°) em NUM_LIDAR_SECTORS
# setores, onde cada um fica com a menor leitura.
NUM_LIDAR_SECTORS = 30
LIDAR_FOV_DEG = 270.0
LIDAR_MIN_ANGLE_DEG = -LIDAR_FOV_DEG / 2.0  # -135 degrees
SECTOR_WIDTH_DEG = LIDAR_FOV_DEG / NUM_LIDAR_SECTORS  # 9 degrees/sector


def normalize_degrees(degrees: float):
    """Normaliza para (-180, 180], independente da convenção de sinal
    usada pelo driver do lidar em LaserScan.angle_min/angle_increment."""
    degrees = degrees % 360.0
    if degrees > 180.0:
        degrees -= 360.0
    return degrees


def sector_from_angle(degrees: float):
    """Índice do setor (0..NUM_LIDAR_SECTORS-1) dentro do FOV real do
    SICK LMS1xx [-135, 135)°, fora disso retorna None (zona cega)."""
    degrees = normalize_degrees(degrees)
    shifted = degrees - LIDAR_MIN_ANGLE_DEG
    if shifted < 0.0 or shifted >= LIDAR_FOV_DEG:
        return None
    index = int(shifted // SECTOR_WIDTH_DEG)
    return min(index, NUM_LIDAR_SECTORS - 1)


def reduce_lidar_to_sectors(scan: LaserScan, max_range: float):
    sectors = [0.0] * NUM_LIDAR_SECTORS
    min_in_sector = [None] * NUM_LIDAR_SECTORS

    angle = scan.angle_min
    for reading in scan.ranges:
        if math.isfinite(reading) and scan.range_min <= reading <= max_range:
            degrees = math.degrees(angle)
            index = sector_from_angle(degrees)
            if index is not None:
                if min_in_sector[index] is None or reading < min_in_sector[index]:
                    min_in_sector[index] = reading
        angle += scan.angle_increment

    for i in range(NUM_LIDAR_SECTORS):
        if min_in_sector[i] is not None:
            sectors[i] = min_in_sector[i]
    return sectors


def yaw_from_quaternion(q):
    sine = 2.0 * (q.w * q.z + q.x * q.y)
    cosine = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(sine, cosine)


def rotate(dx, dy, angle):
    c = math.cos(angle)
    s = math.sin(angle)
    return c * dx + s * dy, -s * dx + c * dy


class SensorPackerNode(Node):

    def __init__(self):
        super().__init__('sensor_packer_node')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('ground_truth_tf_topic', '/reactive_nav_sim/ground_truth/robot_pose')
        self.declare_parameter('ground_truth_frame', 'a200_0000/robot')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('output_topic', '/reactive_nav/sensor_frame')
        self.declare_parameter('base_frame_id', 'base_link')
        self.declare_parameter('lidar_max_range', 5.0)
        self.declare_parameter('max_sensor_age_sec', 0.5)
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('mode', 'sil')

        self._max_range = float(self.get_parameter('lidar_max_range').value)
        self._max_age = float(self.get_parameter('max_sensor_age_sec').value)
        rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self._mode = str(self.get_parameter('mode').value).lower()

        # No modo hil, header.stamp precisa usar o mesmo domínio de clock da placa
        # stm32 (sincronizado via rmw_uros_sync_session), não o /clock simulado do Gazebo.
        self._stamp_clock = (
            Clock(clock_type=ClockType.SYSTEM_TIME) if self._mode == 'hil' else None)

        self._lidar = None
        self._ground_truth = None
        self._goal_world = None

        scan_topic = self.get_parameter('scan_topic').value
        ground_truth_tf_topic = self.get_parameter('ground_truth_tf_topic').value
        self._ground_truth_frame = self.get_parameter('ground_truth_frame').value
        goal_topic = self.get_parameter('goal_topic').value
        output_topic = self.get_parameter('output_topic').value
        self._base_frame_id = self.get_parameter('base_frame_id').value

        self._pub = self.create_publisher(SensorFrame, output_topic, 10)

        self.create_subscription(LaserScan, scan_topic, self._on_scan,
                                  qos_profile_sensor_data)
        self.create_subscription(
            TFMessage, ground_truth_tf_topic, self._on_ground_truth, 20)

        goal_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Pose2D, goal_topic, self._on_goal, goal_qos)

        self.create_timer(1.0 / rate_hz, self._publish)

        self.get_logger().info(
            f'sensor_packer_node ready: scan={scan_topic} '
            f'ground_truth={ground_truth_tf_topic} (frame={self._ground_truth_frame}) '
            f'goal={goal_topic} output={output_topic}')

    def _on_scan(self, msg: LaserScan):
        sectors = reduce_lidar_to_sectors(msg, self._max_range)
        self._lidar = (sectors, self.get_clock().now())

    def _on_ground_truth(self, msg: TFMessage):
        for t in msg.transforms:
            if t.child_frame_id != self._ground_truth_frame:
                continue
            tr = t.transform.translation
            yaw = yaw_from_quaternion(t.transform.rotation)
            self._ground_truth = ((tr.x, tr.y, yaw), self.get_clock().now())
            return

    def _on_goal(self, msg: Pose2D):
        self._goal_world = ((msg.x, msg.y), self.get_clock().now())

    def _is_source_fresh(self, source):
        if source is None:
            return False
        _, when = source
        age = (self.get_clock().now() - when).nanoseconds / 1e9
        return age <= self._max_age

    def _compute_relative_goal(self, robot_x, robot_y, robot_yaw, goal_x_world, goal_y_world):
        # O ground truth já está no mesmo referencial mundo do goal (/goal_pose,
        # frame "world"), então basta a diferença direta seguida da rotação para o robô.
        dx_world = goal_x_world - robot_x
        dy_world = goal_y_world - robot_y
        return rotate(dx_world, dy_world, robot_yaw)

    def _publish(self):
        if not (self._is_source_fresh(self._lidar)
                and self._is_source_fresh(self._ground_truth)
                and self._goal_world is not None):
            return

        lidar_sectors = self._lidar[0]
        robot_x, robot_y, robot_yaw = self._ground_truth[0]
        goal_x_world, goal_y_world = self._goal_world[0]

        dx, dy = self._compute_relative_goal(
            robot_x, robot_y, robot_yaw, goal_x_world, goal_y_world)

        # SensorFrame carrega só os setores do lidar e o goal relativo ao robô (dx, dy);
        # a pose vem do ground truth do simulador, sem odometria nem erro de localização.
        vector = []
        vector.extend(lidar_sectors)
        vector.extend([dx, dy])

        msg = SensorFrame()
        # _stamp_clock só difere do clock do próprio nó no modo hil (ver __init__).
        stamp_source = self._stamp_clock if self._stamp_clock is not None else self.get_clock()
        msg.header.stamp = stamp_source.now().to_msg()
        msg.header.frame_id = self._base_frame_id
        msg.data = [float(v) for v in vector]
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SensorPackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
