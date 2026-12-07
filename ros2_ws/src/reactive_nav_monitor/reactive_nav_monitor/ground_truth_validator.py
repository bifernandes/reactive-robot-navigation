#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32
from tf2_msgs.msg import TFMessage

from reactive_nav.msg import SensorFrame

from reactive_nav_monitor.sensor_frame_layout import (
    GOAL_RELATIVE_X_INDEX,
    GOAL_RELATIVE_Y_INDEX,
    SENSOR_FRAME_EXPECTED_SIZE,
)


class GroundTruthValidatorNode(Node):

    def __init__(self):
        super().__init__('ground_truth_validator_node')

        self.declare_parameter('ground_truth_tf_topic',
                                '/reactive_nav_sim/ground_truth/robot_pose')
        self.declare_parameter('ground_truth_frame', 'a200_0000/robot')
        self.declare_parameter('sensor_frame_topic', '/reactive_nav/sensor_frame')

        self.declare_parameter('goal_world_x', 0.0)
        self.declare_parameter('goal_world_y', 0.0)
        self.declare_parameter('goal_tolerance', 0.5)
        self.declare_parameter('log_period_sec', 2.0)
        self.declare_parameter('publish_rate_hz', 10.0)

        self.ground_truth_frame = self.get_parameter('ground_truth_frame').value
        self.goal_world_x = float(self.get_parameter('goal_world_x').value)
        self.goal_world_y = float(self.get_parameter('goal_world_y').value)
        self.goal_tolerance = float(self.get_parameter('goal_tolerance').value)

        self._robot_world_pose = None
        self._controller_distance = None
        self._reached_latched = False
        self._already_reported = False

        self._dist_pub = self.create_publisher(
            Float32, '/reactive_nav_monitor/goal_distance', 10)
        self._reached_pub = self.create_publisher(
            Bool, '/reactive_nav_monitor/goal_reached', 10)

        self.create_subscription(
            TFMessage, self.get_parameter('ground_truth_tf_topic').value,
            self._callback_ground_truth, 20)
        self.create_subscription(
            SensorFrame, self.get_parameter('sensor_frame_topic').value,
            self._callback_sensor_frame, 20)

        log_period = float(self.get_parameter('log_period_sec').value)
        self.create_timer(log_period, self._log_comparison)

        rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.create_timer(1.0 / rate_hz, self._publish_ground_truth_signal)

        self.get_logger().info(
            'ground_truth_validator ready -- evaluation only, does not control the robot')

    def _callback_ground_truth(self, msg: TFMessage):
        for t in msg.transforms:
            if t.child_frame_id == self.ground_truth_frame:
                tr = t.transform.translation
                self._robot_world_pose = (tr.x, tr.y)
                return

    def _callback_sensor_frame(self, msg: SensorFrame):
        if len(msg.data) != SENSOR_FRAME_EXPECTED_SIZE:
            # Tamanho inesperado -- nunca indexar às cegas, ou a distância do
            # controlador seria lida do bloco de setores do lidar por engano.
            return
        dx, dy = msg.data[GOAL_RELATIVE_X_INDEX], msg.data[GOAL_RELATIVE_Y_INDEX]
        self._controller_distance = math.hypot(dx, dy)

    def _publish_ground_truth_signal(self):
        if self._robot_world_pose is None:
            return

        rx, ry = self._robot_world_pose
        real_distance = math.hypot(self.goal_world_x - rx, self.goal_world_y - ry)

        if real_distance <= self.goal_tolerance:
            self._reached_latched = True

        self._dist_pub.publish(Float32(data=real_distance))
        self._reached_pub.publish(Bool(data=self._reached_latched))

    def _log_comparison(self):
        if self._robot_world_pose is None or self._controller_distance is None:
            return

        rx, ry = self._robot_world_pose
        real_distance = math.hypot(self.goal_world_x - rx, self.goal_world_y - ry)
        # Ambos os lados vêm da ground-truth; a diferença aqui é só o atraso de
        # amostragem, não deriva de odometria.
        error = abs(real_distance - self._controller_distance)

        self.get_logger().info(
            f'robot(world)=({rx:.2f}, {ry:.2f}) '
            f'goal(world)=({self.goal_world_x:.2f}, {self.goal_world_y:.2f}) '
            f'real_distance={real_distance:.2f} m '
            f'controller_distance={self._controller_distance:.2f} m '
            f'sampling_lag_error={error:.2f} m')

        if real_distance <= self.goal_tolerance and not self._already_reported:
            self._already_reported = True
            self.get_logger().info(
                f'robot reached close to the REAL goal '
                f'(tolerance={self.goal_tolerance:.2f} m, '
                f'real_distance={real_distance:.2f} m)')


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthValidatorNode()
    try:
        while rclpy.ok():
            try:
                rclpy.spin(node)
                break
            except RuntimeError as e:
                node.get_logger().warn(
                    f'message discarded (likely NaN/Inf in a pose): {e}')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
