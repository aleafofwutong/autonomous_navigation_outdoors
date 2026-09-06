"""Transform a simulated lidar cloud into the registered map frame."""

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from .pointcloud_utils import cloud_to_xyz, make_xyzi_cloud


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

        self.target_frame = str(self.get_parameter('target_frame').value)
        self.transform_timeout = float(
            self.get_parameter('transform_timeout_s').value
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
        except TransformException:
            return self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                Time(),
                timeout=timeout,
            )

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

        points = cloud_to_xyz(message)
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        registered = transform_xyz(
            points,
            (translation.x, translation.y, translation.z),
            (rotation.x, rotation.y, rotation.z, rotation.w),
        )
        header = Header(
            stamp=message.header.stamp,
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
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
