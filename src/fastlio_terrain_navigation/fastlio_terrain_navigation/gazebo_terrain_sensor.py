"""Publish dense local terrain returns around the Gazebo ground-truth pose."""

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header

from .pointcloud_utils import make_xyzi_cloud
from .terrain_simulator import build_world_points


def points_in_sensor_range(points, x, y, sensor_range):
    """Select only terrain points inside the current planar sensor range."""
    points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    squared_range = float(sensor_range) ** 2
    visible = (
        (points[:, 0] - float(x)) ** 2
        + (points[:, 1] - float(y)) ** 2
        <= squared_range
    )
    return np.ascontiguousarray(points[visible])


def add_gaussian_noise(points, xy_stddev, z_stddev, rng):
    """Perturb one scan without changing the sampled world surface."""
    if xy_stddev < 0.0 or z_stddev < 0.0:
        raise ValueError(
            'point cloud noise standard deviations must be nonnegative'
        )
    xyz = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    if not xyz.size or (xy_stddev == 0.0 and z_stddev == 0.0):
        return np.ascontiguousarray(xyz.copy())
    offsets = rng.normal(
        loc=0.0, scale=(xy_stddev, xy_stddev, z_stddev), size=xyz.shape
    )
    return np.ascontiguousarray(xyz + offsets.astype(np.float32))


class GazeboTerrainSensor(Node):
    def __init__(self):
        super().__init__('gazebo_terrain_sensor')
        self.declare_parameter('odometry_topic', '/terrain/odometry_3d')
        self.declare_parameter('cloud_topic', '/cloud_registered')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('sensor_range', 7.0)
        self.declare_parameter('cloud_period', 0.5)
        self.declare_parameter('surface_spacing', 0.10)
        self.declare_parameter('terrain_profile', 'demo')
        self.declare_parameter('noise_xy_stddev', 0.06)
        self.declare_parameter('noise_z_stddev', 0.015)
        self.declare_parameter('noise_seed', -1)

        self.map_frame = str(self.get_parameter('map_frame').value)
        self.sensor_range = float(self.get_parameter('sensor_range').value)
        seed = int(self.get_parameter('noise_seed').value)
        self.rng = np.random.default_rng(None if seed < 0 else seed)
        self.world_points = build_world_points(
            float(self.get_parameter('surface_spacing').value),
            str(self.get_parameter('terrain_profile').value),
        )
        self.x = 0.0
        self.y = 0.0
        self.pose_received = False
        self.publisher = self.create_publisher(
            PointCloud2,
            str(self.get_parameter('cloud_topic').value),
            2,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter('odometry_topic').value),
            self._odometry_callback,
            20,
        )
        self.create_timer(
            float(self.get_parameter('cloud_period').value),
            self._publish_cloud,
        )

    def _odometry_callback(self, message):
        self.x = message.pose.pose.position.x
        self.y = message.pose.pose.position.y
        self.pose_received = True

    def _publish_cloud(self):
        if not self.pose_received:
            return
        points = points_in_sensor_range(
            self.world_points, self.x, self.y, self.sensor_range
        )
        points = add_gaussian_noise(
            points,
            float(self.get_parameter('noise_xy_stddev').value),
            float(self.get_parameter('noise_z_stddev').value),
            self.rng,
        )
        header = Header(
            stamp=self.get_clock().now().to_msg(),
            frame_id=self.map_frame,
        )
        self.publisher.publish(
            make_xyzi_cloud(header, points, points[:, 2])
        )


def main(args=None):
    rclpy.init(args=args)
    node = GazeboTerrainSensor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
