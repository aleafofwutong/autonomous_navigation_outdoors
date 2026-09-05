"""Project Nav2's planar path onto the measured 2.5D terrain surface."""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2

from .geometry import quaternion_from_euler, yaw_from_quaternion
from .pointcloud_utils import cloud_to_xyz


class TerrainPathProjector(Node):
    def __init__(self):
        super().__init__('terrain_path_projector')
        self.declare_parameter('input_path_topic', '/plan')
        self.declare_parameter('elevation_topic', '/terrain_map/elevation')
        self.declare_parameter('output_path_topic', '/terrain_path_3d')
        self.declare_parameter('resolution', 0.10)
        self.declare_parameter('origin_x', -20.0)
        self.declare_parameter('origin_y', -20.0)
        self.declare_parameter('z_offset', 0.04)
        self.resolution = float(self.get_parameter('resolution').value)
        self.origin_x = float(self.get_parameter('origin_x').value)
        self.origin_y = float(self.get_parameter('origin_y').value)
        self.z_offset = float(self.get_parameter('z_offset').value)
        self.elevation = {}
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.path_pub = self.create_publisher(
            Path, self.get_parameter('output_path_topic').value, map_qos
        )
        self.create_subscription(
            PointCloud2,
            self.get_parameter('elevation_topic').value,
            self._elevation_callback,
            map_qos,
        )
        self.create_subscription(
            Path,
            self.get_parameter('input_path_topic').value,
            self._path_callback,
            10,
        )

    def _key(self, x, y):
        return (
            int(math.floor((float(x) - self.origin_x) / self.resolution)),
            int(math.floor((float(y) - self.origin_y) / self.resolution)),
        )

    def _elevation_callback(self, message):
        points = cloud_to_xyz(message)
        self.elevation = {
            self._key(point[0], point[1]): float(point[2])
            for point in points
        }

    def _height(self, x, y, fallback):
        return self.elevation.get(self._key(x, y), fallback)

    def _path_callback(self, source):
        projected = Path()
        projected.header = source.header
        previous_z = 0.0
        for source_pose in source.poses:
            x = source_pose.pose.position.x
            y = source_pose.pose.position.y
            z = self._height(x, y, previous_z)
            previous_z = z
            dz_dx = (
                self._height(x + self.resolution, y, z)
                - self._height(x - self.resolution, y, z)
            ) / (2.0 * self.resolution)
            dz_dy = (
                self._height(x, y + self.resolution, z)
                - self._height(x, y - self.resolution, z)
            ) / (2.0 * self.resolution)
            yaw = yaw_from_quaternion(source_pose.pose.orientation)
            forward_slope = dz_dx * math.cos(yaw) + dz_dy * math.sin(yaw)
            lateral_slope = -dz_dx * math.sin(yaw) + dz_dy * math.cos(yaw)
            pitch = -math.atan(forward_slope)
            roll = math.atan(lateral_slope)
            quaternion = quaternion_from_euler(roll, pitch, yaw)

            pose = PoseStamped()
            pose.header = source_pose.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = z + self.z_offset
            pose.pose.orientation.x = quaternion[0]
            pose.pose.orientation.y = quaternion[1]
            pose.pose.orientation.z = quaternion[2]
            pose.pose.orientation.w = quaternion[3]
            projected.poses.append(pose)
        self.path_pub.publish(projected)


def main(args=None):
    rclpy.init(args=args)
    node = TerrainPathProjector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
