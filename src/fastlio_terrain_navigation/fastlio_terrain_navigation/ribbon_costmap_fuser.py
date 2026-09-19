"""Overlay camera-derived red-ribbon boundaries on the 2.5D terrain map."""

from collections import deque
import copy
import time

from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool

from .geometry import yaw_from_quaternion
from .ribbon_costmap_core import (
    overlay_boundary_tracks,
    transform_planar_points,
)


class RibbonCostmapFuser(Node):
    def __init__(self):
        super().__init__('ribbon_costmap_fuser')
        self.declare_parameter('terrain_costmap_topic', '/terrain_map/costmap')
        self.declare_parameter(
            'boundary_cloud_topic', '/red_boundary/boundary_cloud'
        )
        self.declare_parameter(
            'perception_valid_topic', '/red_boundary/perception_valid'
        )
        self.declare_parameter('odometry_topic', '/terrain/odometry_3d')
        self.declare_parameter(
            'output_costmap_topic', '/terrain_map/ribbon_costmap'
        )
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('pose_timeout_s', 0.30)
        self.declare_parameter('observation_ttl_s', 8.0)
        self.declare_parameter('boundary_thickness_m', 0.08)

        self.base_map = None
        self.pose = None
        self.pose_time = None
        self.perception_valid = False
        self.observations = deque()
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.publisher = self.create_publisher(
            OccupancyGrid,
            self.get_parameter('output_costmap_topic').value,
            map_qos,
        )
        self.create_subscription(
            OccupancyGrid,
            self.get_parameter('terrain_costmap_topic').value,
            self._map_callback,
            map_qos,
        )
        self.create_subscription(
            PointCloud2,
            self.get_parameter('boundary_cloud_topic').value,
            self._boundary_callback,
            5,
        )
        self.create_subscription(
            Bool,
            self.get_parameter('perception_valid_topic').value,
            self._valid_callback,
            5,
        )
        self.create_subscription(
            Odometry,
            self.get_parameter('odometry_topic').value,
            self._odometry_callback,
            20,
        )
        self.create_timer(0.25, self._publish)

    def _valid_callback(self, message):
        self.perception_valid = bool(message.data)
        if not self.perception_valid:
            self.observations.clear()

    def _odometry_callback(self, message):
        if message.header.frame_id.lstrip('/') != str(
            self.get_parameter('map_frame').value
        ).lstrip('/'):
            return
        position = message.pose.pose.position
        self.pose = (
            position.x,
            position.y,
            yaw_from_quaternion(message.pose.pose.orientation),
        )
        self.pose_time = time.monotonic()

    def _map_callback(self, message):
        expected = int(message.info.width) * int(message.info.height)
        if expected > 0 and len(message.data) == expected:
            self.base_map = message
            self._publish()

    def _boundary_callback(self, message):
        now = time.monotonic()
        if (
            not self.perception_valid
            or self.pose is None
            or self.pose_time is None
            or now - self.pose_time
            > float(self.get_parameter('pose_timeout_s').value)
            or message.header.frame_id.lstrip('/') != str(
                self.get_parameter('base_frame').value
            ).lstrip('/')
        ):
            return
        fields = {field.name for field in message.fields}
        if not {'x', 'y', 'z', 'intensity'}.issubset(fields):
            return
        raw = point_cloud2.read_points(
            message,
            field_names=('x', 'y', 'z', 'intensity'),
            skip_nans=True,
        )
        if raw.size == 0:
            return
        xyz = np.column_stack((raw['x'], raw['y'], raw['z']))
        intensity = np.asarray(raw['intensity']).reshape(-1)
        tracks = []
        for side in (1.0, 2.0):
            points = xyz[np.isclose(intensity, side)]
            if points.shape[0] >= 2:
                tracks.append(transform_planar_points(points, self.pose))
        if len(tracks) == 2:
            self.observations.append((now, tracks))
            self._publish()

    def _publish(self):
        if self.base_map is None:
            return
        now = time.monotonic()
        ttl = float(self.get_parameter('observation_ttl_s').value)
        while self.observations and now - self.observations[0][0] > ttl:
            self.observations.popleft()
        source = self.base_map
        costs = np.asarray(source.data, dtype=np.int16).reshape(
            int(source.info.height), int(source.info.width)
        )
        tracks = [track for _, pair in self.observations for track in pair]
        fused = overlay_boundary_tracks(
            costs,
            tracks,
            float(source.info.resolution),
            float(source.info.origin.position.x),
            float(source.info.origin.position.y),
            float(self.get_parameter('boundary_thickness_m').value),
        )
        output = copy.deepcopy(source)
        output.header.stamp = self.get_clock().now().to_msg()
        output.data = fused.astype(np.int8).ravel().tolist()
        self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = RibbonCostmapFuser()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
