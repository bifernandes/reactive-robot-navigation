#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import Pose2D, PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def _yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                       1.0 - 2.0 * (q.y * q.y + q.z * q.z))

class GoalInputNode(Node):

    def __init__(self):
        super().__init__('goal_input_node')

        self.declare_parameter('goal_x_world', 8.0)
        self.declare_parameter('goal_y_world', 0.0)
        self.declare_parameter('goal_clicked_topic', '/goal_pose_clicked')
        self.declare_parameter('expected_frame_id', 'world')

        goal_x = float(self.get_parameter('goal_x_world').value)
        goal_y = float(self.get_parameter('goal_y_world').value)
        goal_clicked_topic = self.get_parameter('goal_clicked_topic').value
        self._expected_frame_id = self.get_parameter('expected_frame_id').value

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(Pose2D, '/goal_pose', qos)

        self.create_subscription(
            PoseStamped, goal_clicked_topic, self._on_click, 10)

        msg = Pose2D()
        msg.x = goal_x
        msg.y = goal_y
        msg.theta = 0.0
        self._pub.publish(msg)

        self.get_logger().info(
            f'goal_input_node ready: scenario goal (world/gazebo frame) = '
            f'({goal_x:.2f}, {goal_y:.2f}). publish a new Pose2D on '
            f'/goal_pose, or click "2D Goal Pose" in rviz (fixed frame = '
            f'"{self._expected_frame_id}") on {goal_clicked_topic}, to change '
            f'the goal at runtime.')

    def _on_click(self, msg: PoseStamped):
        frame_id = msg.header.frame_id
        if frame_id and frame_id != self._expected_frame_id:
            self.get_logger().warn(
                f'click received in frame "{frame_id}", expected '
                f'"{self._expected_frame_id}". check the rviz Fixed Frame. '
                f'publishing anyway, without reprojecting.')

        pose2d = Pose2D()
        pose2d.x = msg.pose.position.x
        pose2d.y = msg.pose.position.y
        pose2d.theta = _yaw_from_quaternion(msg.pose.orientation)
        self._pub.publish(pose2d)

        self.get_logger().info(
            f'new goal via rviz click: '
            f'({pose2d.x:.2f}, {pose2d.y:.2f}), theta={pose2d.theta:.2f}')


def main(args=None):
    rclpy.init(args=args)
    node = GoalInputNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
