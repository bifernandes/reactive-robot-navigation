#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import Point, Pose2D, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker

from reactive_nav.msg import SensorFrame

from reactive_nav_monitor.sensor_frame_layout import (
    GOAL_RELATIVE_X_INDEX,
    GOAL_RELATIVE_Y_INDEX,
    SENSOR_FRAME_EXPECTED_SIZE,
)


def yaw_from_quaternion(q):
    sine = 2.0 * (q.w * q.z + q.x * q.y)
    cosine = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(sine, cosine)


def rotate(dx, dy, angle):
    c = math.cos(angle)
    s = math.sin(angle)
    return c * dx + s * dy, -s * dx + c * dy


class TrajectoryVisualizer(Node):

    def __init__(self):
        super().__init__('trajectory_visualizer')

        self.declare_parameter('ground_truth_tf_topic',
                                '/reactive_nav_sim/ground_truth/robot_pose')
        self.declare_parameter('ground_truth_frame', 'a200_0000/robot')
        self.declare_parameter('trajectory_frame', 'world')

        self.declare_parameter('sensor_frame_topic', '/reactive_nav/sensor_frame')

        self.declare_parameter('goal_frame', 'world')
        self.declare_parameter('trajectory_min_distance', 0.02)
        self.declare_parameter('trajectory_publish_rate', 10.0)
        self.declare_parameter('goal_marker_size', 0.3)

        self.ground_truth_frame = self.get_parameter('ground_truth_frame').value
        self.frame = self.get_parameter('trajectory_frame').value
        self.goal_frame = self.get_parameter('goal_frame').value
        self.min_distance = float(self.get_parameter('trajectory_min_distance').value)
        rate_hz = float(self.get_parameter('trajectory_publish_rate').value)

        self._gt_path = Path()
        self._gt_path.header.frame_id = self.frame
        self._gt_last_point = None
        self._gt_current_pose = None

        self._goal = None
        self._goal_relative = None

        self._gt_path_pub = self.create_publisher(
            Path, '/reactive_nav_monitor/ground_truth_trajectory', 10)
        self._marker_pub = self.create_publisher(
            Marker, '/reactive_nav_monitor/goal_marker', 10)
        self._relative_marker_pub = self.create_publisher(
            Marker, '/reactive_nav_monitor/goal_relative_marker', 10)

        self.create_subscription(
            TFMessage, self.get_parameter('ground_truth_tf_topic').value,
            self._on_ground_truth, 20)

        goal_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Pose2D, '/goal_pose', self._on_goal, goal_qos)

        self.create_subscription(
            SensorFrame, self.get_parameter('sensor_frame_topic').value,
            self._on_sensor_frame, 20)

        self.create_timer(1.0 / rate_hz, self._publish_trajectories)
        self.create_timer(1.0, self._publish_goal_marker)
        # A linha azul (meta relativa) é republicada em _on_ground_truth a
        # cada nova pose, não por este timer de taxa fixa.

        self.get_logger().info('trajectory_visualizer ready')

    def _on_goal(self, msg: Pose2D):
        new_goal = (msg.x, msg.y)
        if self._goal is not None and new_goal != self._goal:
            self._gt_path.poses.clear()
            self._gt_last_point = None
            self.get_logger().info(
                f'new goal ({new_goal[0]:.2f}, {new_goal[1]:.2f}) -- '
                f'trajectories reset')
        self._goal = new_goal

    def _on_ground_truth(self, msg: TFMessage):
        for t in msg.transforms:
            if t.child_frame_id != self.ground_truth_frame:
                continue
            tr = t.transform.translation
            self._gt_current_pose = (tr.x, tr.y, yaw_from_quaternion(t.transform.rotation))

            # Redesenha a linha azul (meta relativa) a cada nova pose, na
            # mesma taxa do TF.
            self._publish_relative_marker()

            if self._gt_last_point is not None:
                d = math.hypot(tr.x - self._gt_last_point[0], tr.y - self._gt_last_point[1])
                if d < self.min_distance:
                    return

            point = PoseStamped()
            point.header.frame_id = self.frame
            point.header.stamp = t.header.stamp
            point.pose.position.x = tr.x
            point.pose.position.y = tr.y
            point.pose.position.z = tr.z
            point.pose.orientation = t.transform.rotation
            self._gt_path.poses.append(point)
            self._gt_last_point = (tr.x, tr.y)
            return

    def _on_sensor_frame(self, msg: SensorFrame):
        if len(msg.data) != SENSOR_FRAME_EXPECTED_SIZE:
            # Tamanho inesperado -- nunca indexar às cegas, ou o marcador leria
            # distâncias do lidar como se fossem (dx, dy).
            return
        self._goal_relative = (
            msg.data[GOAL_RELATIVE_X_INDEX],
            msg.data[GOAL_RELATIVE_Y_INDEX],
        )

    def _publish_trajectories(self):
        now = self.get_clock().now().to_msg()
        self._gt_path.header.stamp = now
        self._gt_path_pub.publish(self._gt_path)

    def _publish_goal_marker(self):
        if self._goal is None:
            return
        gx, gy = self._goal
        size = float(self.get_parameter('goal_marker_size').value)

        marker = Marker()
        marker.header.frame_id = self.goal_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'reactive_nav_goal'
        marker.id = 0
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.points = [
            Point(x=gx - size, y=gy, z=0.02),
            Point(x=gx + size, y=gy, z=0.02),
            Point(x=gx, y=gy - size, z=0.02),
            Point(x=gx, y=gy + size, z=0.02),
        ]
        marker.scale.x = 0.03
        marker.color.r = 0.1
        marker.color.g = 0.9
        marker.color.b = 0.1
        marker.color.a = 0.9
        self._marker_pub.publish(marker)

    def _publish_relative_marker(self):
        if self._goal_relative is None or self._gt_current_pose is None:
            return

        dx_local, dy_local = self._goal_relative
        rx, ry, current_yaw = self._gt_current_pose
        dx_world, dy_world = rotate(dx_local, dy_local, -current_yaw)
        gx = rx + dx_world
        gy = ry + dy_world

        marker = Marker()
        marker.header.frame_id = self.frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'reactive_nav_goal_relative'
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.points = [
            Point(x=rx, y=ry, z=0.05),
            Point(x=gx, y=gy, z=0.05),
        ]
        marker.scale.x = 0.04
        marker.scale.y = 0.08
        marker.scale.z = 0.12
        marker.color.r = 0.1
        marker.color.g = 0.6
        marker.color.b = 0.9
        marker.color.a = 0.8
        self._relative_marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryVisualizer()
    try:
        while rclpy.ok():
            try:
                rclpy.spin(node)
                break
            except RuntimeError as e:
                node.get_logger().warn(
                    f'message dropped (likely NaN/Inf in a pose): {e}')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
