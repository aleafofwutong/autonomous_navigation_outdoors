"""Register dual-lidar rosbag data against its recorded 6DoF odometry."""

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header

from .pointcloud_utils import cloud_to_xyz, make_xyzi_cloud
from .registered_cloud_bridge import transform_xyz


def register_sensor_points(
    points,
    sensor_translation,
    sensor_rotation,
    body_translation,
    body_rotation,
):
    """Apply sensor-to-body and body-to-map rigid transforms."""
    body_points = transform_xyz(
        points, sensor_translation, sensor_rotation
    )
    return transform_xyz(body_points, body_translation, body_rotation)


class BagLidarBridge(Node):
    def __init__(self):
        super().__init__('bag_lidar_bridge')
        self.declare_parameter('front_topic', '/front_lidar')
        self.declare_parameter('rear_topic', '/rear_lidar')
        self.declare_parameter(
            'input_odometry_topic', '/odom/current_pose'
        )
        self.declare_parameter('output_cloud_topic', '/cloud_registered')
        self.declare_parameter('output_odometry_topic', '/Odometry')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter(
            'front_translation', [0.28, 0.0, 0.0]
        )
        self.declare_parameter(
            'front_rotation_xyzw', [0.0, 0.0, 1.0, 0.0]
        )
        self.declare_parameter(
            'rear_translation', [-0.28, 0.0, 0.0]
        )
        self.declare_parameter(
            'rear_rotation_xyzw', [0.0, 0.0, 0.0, 1.0]
        )
        self.declare_parameter('min_cloud_period_s', 0.20)

        self.map_frame = str(self.get_parameter('map_frame').value)
        self.transforms = {
            'front': self._sensor_transform('front'),
            'rear': self._sensor_transform('rear'),
        }
        self.body_translation = None
        self.body_rotation = None
        self.last_cloud_ns = {'front': None, 'rear': None}
        self.min_cloud_period_ns = int(
            float(self.get_parameter('min_cloud_period_s').value) * 1e9
        )
        self.waiting_warning_ns = None

        self.cloud_publisher = self.create_publisher(
            PointCloud2,
            str(self.get_parameter('output_cloud_topic').value),
            2,
        )
        self.odometry_publisher = self.create_publisher(
            Odometry,
            str(self.get_parameter('output_odometry_topic').value),
            20,
        )
        self.create_subscription(
            PointCloud2,
            str(self.get_parameter('front_topic').value),
            lambda message: self._cloud_callback('front', message),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            PointCloud2,
            str(self.get_parameter('rear_topic').value),
            lambda message: self._cloud_callback('rear', message),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter('input_odometry_topic').value),
            self._odometry_callback,
            20,
        )
        self.get_logger().info(
            'Dual-lidar bag bridge ready; output stamps use playback time'
        )

    def _sensor_transform(self, prefix):
        translation = tuple(
            float(value) for value in
            self.get_parameter(f'{prefix}_translation').value
        )
        rotation = tuple(
            float(value) for value in
            self.get_parameter(f'{prefix}_rotation_xyzw').value
        )
        if len(translation) != 3 or len(rotation) != 4:
            raise ValueError(
                f'{prefix} transform must contain 3 translation and '
                '4 quaternion values'
            )
        return translation, rotation

    def _odometry_callback(self, message):
        pose = message.pose.pose
        self.body_translation = (
            pose.position.x,
            pose.position.y,
            pose.position.z,
        )
        self.body_rotation = (
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
        self.odometry_publisher.publish(message)

    def _cloud_callback(self, name, message):
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        if self.body_translation is None:
            if (
                self.waiting_warning_ns is None
                or now_ns - self.waiting_warning_ns >= 5_000_000_000
            ):
                self.get_logger().warning(
                    'waiting for recorded odometry before registering clouds'
                )
                self.waiting_warning_ns = now_ns
            return
        previous = self.last_cloud_ns[name]
        if (
            previous is not None
            and now_ns >= previous
            and now_ns - previous < self.min_cloud_period_ns
        ):
            return
        self.last_cloud_ns[name] = now_ns

        points = cloud_to_xyz(message)
        translation, rotation = self.transforms[name]
        registered = register_sensor_points(
            points,
            translation,
            rotation,
            self.body_translation,
            self.body_rotation,
        )
        header = Header(stamp=now.to_msg(), frame_id=self.map_frame)
        self.cloud_publisher.publish(make_xyzi_cloud(header, registered))


def main(args=None):
    rclpy.init(args=args)
    node = BagLidarBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

