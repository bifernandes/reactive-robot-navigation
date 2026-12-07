#!/usr/bin/env python3
import math
import os
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, Quaternion
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray


def _float_list(text, count, default):
    if text is None:
        return list(default)
    values = text.split()
    if len(values) < count:
        values = values + ['0'] * (count - len(values))
    return [float(v) for v in values[:count]]


def _read_pose(pose_element):
    if pose_element is None:
        return 0.0, 0.0, 0.0
    x, y, _z, _roll, _pitch, yaw = _float_list(pose_element.text, 6, [0.0] * 6)
    return x, y, yaw


def _read_color(visual, default=(0.6, 0.6, 0.6, 1.0)):
    if visual is None:
        return default
    material = visual.find('material')
    if material is None:
        return default
    ambient = material.find('ambient')
    if ambient is None:
        return default
    r, g, b, a = _float_list(ambient.text, 4, list(default))
    return (r, g, b, a)


class SdfObstacle:
    def __init__(self, name, obstacle_type, x, y, yaw, color, **dims):
        self.name = name
        self.type = obstacle_type
        self.x = x
        self.y = y
        self.yaw = yaw
        self.color = color
        self.dims = dims


def extract_obstacles(sdf_path):
    tree = ET.parse(sdf_path)
    obstacles = []
    for model in tree.getroot().findall('.//model'):
        name = model.get('name', '')
        if name == 'ground_plane':
            continue
        link = model.find('link')
        if link is None:
            continue
        collision = link.find('collision')
        if collision is None:
            continue
        geometry = collision.find('geometry')
        if geometry is None:
            continue
        if geometry.find('plane') is not None:
            continue

        x, y, yaw = _read_pose(model.find('pose'))
        color = _read_color(link.find('visual'))

        cylinder = geometry.find('cylinder')
        sphere = geometry.find('sphere')
        box = geometry.find('box')
        if cylinder is not None:
            radius = float(cylinder.findtext('radius', default='0.3'))
            obstacles.append(SdfObstacle(name, 'cylinder', x, y, yaw, color, radius=radius))
        elif sphere is not None:
            radius = float(sphere.findtext('radius', default='0.3'))
            obstacles.append(SdfObstacle(name, 'sphere', x, y, yaw, color, radius=radius))
        elif box is not None:
            sx, sy, _sz = _float_list(box.findtext('size'), 3, [0.5, 0.5, 0.5])
            obstacles.append(SdfObstacle(name, 'box', x, y, yaw, color, size_x=sx, size_y=sy))
    return obstacles


def yaw_from_quaternion(q):
    sine = 2.0 * (q.w * q.z + q.x * q.y)
    cosine = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(sine, cosine)


class ObstacleZoneVisualizer(Node):

    def __init__(self):
        super().__init__('obstacle_zone_visualizer')

        self.declare_parameter('world', '')
        self.declare_parameter('world_sdf_path', '')
        self.declare_parameter('frame_id', 'world')
        self.declare_parameter('footprint_height', 0.02)
        self.declare_parameter('publish_rate_hz', 2.0)

        self.frame_id = str(self.get_parameter('frame_id').value)
        footprint_height = float(self.get_parameter('footprint_height').value)
        self.footprint_z = footprint_height / 2.0 + 0.001

        sdf_path = self._resolve_sdf_path()
        self.obstacles = extract_obstacles(sdf_path) if sdf_path else []
        self.get_logger().info(
            f'obstacles loaded: {len(self.obstacles)} (sdf={sdf_path})')

        self._dynamic_poses = {}
        self._pending_names = {obstacle.name for obstacle in self.obstacles}
        self._dynamic_subscriptions = []
        self.create_timer(2.0, self._try_subscribe_dynamic_poses)

        self.marker_publisher = self.create_publisher(
            MarkerArray, '/reactive_nav_monitor/obstacle_zones', 10)

        publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.create_timer(1.0 / publish_rate_hz, self._publish_markers)

        self.get_logger().info('obstacle_zone_visualizer ready')

    def _resolve_sdf_path(self):
        override_path = str(self.get_parameter('world_sdf_path').value)
        if override_path:
            return override_path

        world_name = str(self.get_parameter('world').value)
        if not world_name:
            self.get_logger().warn(
                "parameter 'world' is empty -- no obstacle will be drawn")
            return None

        try:
            share_directory = get_package_share_directory('reactive_nav_sim')
        except Exception as error:
            self.get_logger().error(
                f'could not locate the reactive_nav_sim package: {error}')
            return None

        path = os.path.join(share_directory, 'worlds', f'{world_name}.sdf')
        if not os.path.isfile(path):
            self.get_logger().error(f'.sdf file not found: {path}')
            return None
        return path

    def _try_subscribe_dynamic_poses(self):
        if not self._pending_names:
            return
        topics = dict(self.get_topic_names_and_types())
        for name in list(self._pending_names):
            topic = f'/reactive_nav_sim/ground_truth/{name}_pose'
            if topic in topics:
                sub = self.create_subscription(
                    TFMessage, topic, self._dynamic_pose_callback_factory(name), 10)
                self._dynamic_subscriptions.append(sub)
                self._pending_names.discard(name)

    def _dynamic_pose_callback_factory(self, name):
        def callback(msg):
            for transform in msg.transforms:
                tr = transform.transform.translation
                rot = transform.transform.rotation
                self._dynamic_poses[name] = (tr.x, tr.y, yaw_from_quaternion(rot))
        return callback

    def _publish_markers(self):
        if not self.obstacles:
            return

        now = rclpy.time.Time().to_msg()
        marker_array = MarkerArray()

        for i, obstacle in enumerate(self.obstacles):
            x, y, yaw = self._dynamic_poses.get(
                obstacle.name, (obstacle.x, obstacle.y, obstacle.yaw))

            footprint = Marker()
            footprint.header.frame_id = self.frame_id
            footprint.header.stamp = now
            footprint.ns = 'obstacle_footprint'
            footprint.id = i
            footprint.action = Marker.ADD
            r, g, b, _a = obstacle.color
            footprint.color = ColorRGBA(r=r, g=g, b=b, a=0.95)

            if obstacle.type in ('cylinder', 'sphere'):
                radius = obstacle.dims['radius']
                footprint.type = Marker.CYLINDER
                footprint.scale.x = 2.0 * radius
                footprint.scale.y = 2.0 * radius
                footprint.scale.z = 0.01
                footprint.pose = Pose()
                footprint.pose.position.x = x
                footprint.pose.position.y = y
                footprint.pose.position.z = self.footprint_z
                footprint.pose.orientation = Quaternion(w=1.0)
            else:
                footprint.type = Marker.CUBE
                footprint.scale.x = obstacle.dims['size_x']
                footprint.scale.y = obstacle.dims['size_y']
                footprint.scale.z = 0.01
                footprint.pose = Pose()
                footprint.pose.position.x = x
                footprint.pose.position.y = y
                footprint.pose.position.z = self.footprint_z
                footprint.pose.orientation = Quaternion(
                    z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))
            marker_array.markers.append(footprint)

        self.marker_publisher.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleZoneVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
