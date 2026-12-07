#!/usr/bin/env python3
"""Publica world -> base_link direto do ground truth do Gazebo, no lugar da
cadeia world->odom + odom->base_link (ekf_node, desativado em robot.yaml)."""
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster


class GroundTruthTfBroadcaster(Node):

    def __init__(self):
        super().__init__('ground_truth_tf_broadcaster')

        self.declare_parameter('ground_truth_tf_topic',
                                '/reactive_nav_sim/ground_truth/robot_pose')
        self.declare_parameter('ground_truth_frame', 'a200_0000/robot')
        self.declare_parameter('world_frame', 'world')
        self.declare_parameter('base_frame_id', 'base_link')

        ground_truth_tf_topic = self.get_parameter('ground_truth_tf_topic').value
        self._ground_truth_frame = self.get_parameter('ground_truth_frame').value
        self._world_frame = self.get_parameter('world_frame').value
        self._base_frame_id = self.get_parameter('base_frame_id').value

        self._br = TransformBroadcaster(self)

        self.create_subscription(
            TFMessage, ground_truth_tf_topic, self._on_ground_truth, 20)

        self.get_logger().info(
            f'ground_truth_tf_broadcaster ready: publishing '
            f'"{self._world_frame}" -> "{self._base_frame_id}" from the '
            f'ground-truth on {ground_truth_tf_topic} (frame='
            f'"{self._ground_truth_frame}")')

    def _on_ground_truth(self, msg: TFMessage):
        for t in msg.transforms:
            if t.child_frame_id != self._ground_truth_frame:
                continue
            output_transform = TransformStamped()
            output_transform.header.stamp = t.header.stamp
            output_transform.header.frame_id = self._world_frame
            output_transform.child_frame_id = self._base_frame_id
            output_transform.transform = t.transform
            self._br.sendTransform(output_transform)
            return


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthTfBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
