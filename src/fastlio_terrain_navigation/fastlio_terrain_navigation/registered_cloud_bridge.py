"""Transform a simulated lidar cloud into the registered map frame."""

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from .pointcloud_utils import cloud_to_xyz, make_xyzi_cloud


def filter_planar_self_returns(points, center_x, center_y, radius):
    """Remove robot returns in the lidar frame before applying a delayed TF."""
    xyz = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    if radius <= 0.0 or xyz.size == 0:
        return np.ascontiguousarray(xyz)
    squared_distance = (
        (xyz[:, 0] - float(center_x)) ** 2
        + (xyz[:, 1] - float(center_y)) ** 2
    )
    return np.ascontiguousarray(xyz[squared_distance >= float(radius) ** 2])


def transform_xyz(points, translation, quaternion):
    """Apply a translation and quaternion rotation to Nx3 points."""
    xyz = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    tx, ty, tz = translation
    qx, qy, qz, qw = quaternion
    norm = float(np.linalg.norm((qx, qy, qz, qw)))
    if norm <= np.finfo(np.float32).eps:
        raise ValueError('transform quaternion must be non-zero')
    qx, qy, qz, qw = (
        qx / norm, qy / norm, qz / norm, qw / norm
    )
    rotation = np.array([
        [
            1.0 - 2.0 * (qy * qy + qz * qz),
            2.0 * (qx * qy - qz * qw),
            2.0 * (qx * qz + qy * qw),
        ],
        [
            2.0 * (qx * qy + qz * qw),
            1.0 - 2.0 * (qx * qx + qz * qz),
            2.0 * (qy * qz - qx * qw),
        ],
        [
            2.0 * (qx * qz - qy * qw),
            2.0 * (qy * qz + qx * qw),
            1.0 - 2.0 * (qx * qx + qy * qy),
        ],
    ], dtype=np.float32)
    return np.ascontiguousarray(
        xyz @ rotation.T + np.asarray((tx, ty, tz), dtype=np.float32)
    )


class RegisteredCloudBridge(Node):
    def __init__(self):
        super().__init__('registered_cloud_bridge')
        self.declare_parameter('input_topic', '/gazebo/points')
        self.declare_parameter('output_topic', '/cloud_registered')
        self.declare_parameter('target_frame', 'map')
        self.declare_parameter('transform_timeout_s', 0.08)
        self.declare_parameter('latest_transform_tolerance_s', 0.03)
        self.declare_parameter('self_filter_radius', 0.60)
        self.declare_parameter('self_filter_center_x', 0.0)
        self.declare_parameter('self_filter_center_y', 0.0)

        self.target_frame = str(self.get_parameter('target_frame').value)
        self.transform_timeout = float(
            self.get_parameter('transform_timeout_s').value
        )
        self.latest_transform_tolerance = float(
            self.get_parameter('latest_transform_tolerance_s').value
        )
        self.tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(
            PointCloud2,
            str(self.get_parameter('output_topic').value),
            2,
        )
        self.create_subscription(
            PointCloud2,
            str(self.get_parameter('input_topic').value),
            self._cloud_callback,
            qos_profile_sensor_data,
        )
        self.last_warning_ns = -5_000_000_000

    def _lookup_transform(self, source_frame, stamp):
        timeout = Duration(seconds=self.transform_timeout)
        try:
            return self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                Time.from_msg(stamp),
                timeout=timeout,
            )
        except TransformException as exact_error:
            latest = self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                Time(),
                timeout=timeout,
            )
            requested_ns = (
                int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
            )
            latest_ns = (
                int(latest.header.stamp.sec) * 1_000_000_000
                + int(latest.header.stamp.nanosec)
            )
            tolerance_ns = int(
                self.latest_transform_tolerance * 1_000_000_000
            )
            if (
                requested_ns <= 0
                or latest_ns <= 0
                or abs(latest_ns - requested_ns) > tolerance_ns
            ):
                raise TransformException(
                    'No transform at cloud time and latest transform is '
                    'outside %.3f s tolerance: %s'
                    % (self.latest_transform_tolerance, exact_error)
                )
            return latest

    def _cloud_callback(self, message):
        if not message.header.frame_id:
            self._warn_throttled('Gazebo cloud has no frame_id')
            return
        try:
            transform = self._lookup_transform(
                message.header.frame_id, message.header.stamp
            )
        except TransformException as error:
            self._warn_throttled(
                'waiting for %s -> %s transform: %s'
                % (message.header.frame_id, self.target_frame, error)
            )
            return

        points = filter_planar_self_returns(
            cloud_to_xyz(message),
            self.get_parameter('self_filter_center_x').value,
            self.get_parameter('self_filter_center_y').value,
            self.get_parameter('self_filter_radius').value,
        )
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        registered = transform_xyz(
            points,
            (translation.x, translation.y, translation.z),
            (rotation.x, rotation.y, rotation.z, rotation.w),
        )
        header = Header(
            stamp=transform.header.stamp,
            frame_id=self.target_frame,
        )
        self.publisher.publish(make_xyzi_cloud(header, registered))

    def _warn_throttled(self, message):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self.last_warning_ns < 5_000_000_000:
            return
        self.last_warning_ns = now_ns
        self.get_logger().warning(message)


def main(args=None):
    rclpy.init(args=args)
    node = RegisteredCloudBridge()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
