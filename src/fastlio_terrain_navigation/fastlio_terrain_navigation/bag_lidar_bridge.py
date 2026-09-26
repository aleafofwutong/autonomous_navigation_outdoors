"""Register dual-lidar rosbag data against its recorded 6DoF odometry."""

from collections import deque
import math

import numpy as np

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header

from .pointcloud_utils import cloud_to_xyz, transform_cloud_xyz
from .registered_cloud_bridge import transform_xyz


def _valid_pose_sample(sample):
    """Return a normalized pose sample, or ``None`` when it is malformed."""
    try:
        stamp_ns = int(sample[0])
        translation = np.asarray(sample[1], dtype=np.float64).reshape(3)
        rotation = np.asarray(sample[2], dtype=np.float64).reshape(4)
    except (IndexError, TypeError, ValueError):
        return None
    norm = float(np.linalg.norm(rotation))
    if (
        stamp_ns <= 0
        or not np.isfinite(translation).all()
        or not np.isfinite(rotation).all()
        or not math.isfinite(norm)
        or norm <= np.finfo(np.float64).eps
    ):
        return None
    return stamp_ns, translation, rotation / norm


def slerp_quaternion(first, second, fraction):
    """Interpolate normalized xyzw quaternions along the shortest arc."""
    first = np.asarray(first, dtype=np.float64).reshape(4)
    second = np.asarray(second, dtype=np.float64).reshape(4)
    first_norm = float(np.linalg.norm(first))
    second_norm = float(np.linalg.norm(second))
    if (
        not np.isfinite(first).all()
        or not np.isfinite(second).all()
        or first_norm <= np.finfo(np.float64).eps
        or second_norm <= np.finfo(np.float64).eps
    ):
        raise ValueError('quaternions must be finite and non-zero')
    first = first / first_norm
    second = second / second_norm
    dot = float(np.dot(first, second))
    if dot < 0.0:
        second = -second
        dot = -dot
    dot = float(np.clip(dot, -1.0, 1.0))
    amount = float(fraction)
    if dot > 0.9995:
        result = first + amount * (second - first)
        return result / np.linalg.norm(result)
    angle = math.acos(dot)
    sine = math.sin(angle)
    return (
        math.sin((1.0 - amount) * angle) / sine * first
        + math.sin(amount * angle) / sine * second
    )


def interpolate_6dof_pose(
    samples,
    stamp_ns,
    maximum_time_error_s=0.10,
):
    """Return translation and quaternion aligned to a sensor timestamp.

    Samples contain ``(stamp_ns, xyz, quaternion_xyzw)``. Interpolation is
    used only when both supporting poses are inside the configured time
    tolerance. At either edge, the nearest sample is accepted within the same
    tolerance so small callback-order differences do not discard good data.
    """
    try:
        target = int(stamp_ns)
        maximum_error_s = float(maximum_time_error_s)
    except (TypeError, ValueError):
        return None
    if (
        target <= 0
        or not math.isfinite(maximum_error_s)
        or maximum_error_s < 0.0
    ):
        return None
    valid = [
        pose for pose in (_valid_pose_sample(sample) for sample in samples)
        if pose is not None
    ]
    if not valid:
        return None
    valid.sort(key=lambda sample: sample[0])
    maximum_error_ns = int(round(maximum_error_s * 1e9))
    stamps = np.fromiter(
        (sample[0] for sample in valid), dtype=np.int64, count=len(valid)
    )
    index = int(np.searchsorted(stamps, target, side='left'))

    if index < len(valid) and valid[index][0] == target:
        return valid[index][1].copy(), valid[index][2].copy()
    if index == 0:
        sample = valid[0]
        if sample[0] - target <= maximum_error_ns:
            return sample[1].copy(), sample[2].copy()
        return None
    if index == len(valid):
        sample = valid[-1]
        if target - sample[0] <= maximum_error_ns:
            return sample[1].copy(), sample[2].copy()
        return None

    before = valid[index - 1]
    after = valid[index]
    before_error = target - before[0]
    after_error = after[0] - target
    if max(before_error, after_error) > maximum_error_ns:
        return None
    duration = after[0] - before[0]
    if duration <= 0:
        return before[1].copy(), before[2].copy()
    fraction = before_error / float(duration)
    translation = before[1] + fraction * (after[1] - before[1])
    rotation = slerp_quaternion(before[2], after[2], fraction)
    return translation, rotation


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
        self.declare_parameter('use_front', True)
        self.declare_parameter('use_rear', True)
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
        self.declare_parameter('pose_history_duration_s', 3.0)
        self.declare_parameter('maximum_pose_time_error_s', 0.10)

        self.map_frame = str(self.get_parameter('map_frame').value)
        self.transforms = {
            'front': self._sensor_transform('front'),
            'rear': self._sensor_transform('rear'),
        }
        self.pose_history = deque()
        self.pose_history_duration_ns = int(round(
            max(
                0.1,
                float(self.get_parameter('pose_history_duration_s').value),
            ) * 1e9
        ))
        self.maximum_pose_time_error_s = max(
            0.0,
            float(self.get_parameter('maximum_pose_time_error_s').value),
        )
        self.last_cloud_ns = {'front': None, 'rear': None}
        self.min_cloud_period_ns = int(
            float(self.get_parameter('min_cloud_period_s').value) * 1e9
        )
        self.pose_sync_warning_ns = None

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
        use_front = bool(self.get_parameter('use_front').value)
        use_rear = bool(self.get_parameter('use_rear').value)
        if not use_front and not use_rear:
            raise ValueError('at least one lidar input must be enabled')
        self.cloud_subscriptions = []
        if use_front:
            self.cloud_subscriptions.append(self.create_subscription(
                PointCloud2,
                str(self.get_parameter('front_topic').value),
                lambda message: self._cloud_callback('front', message),
                qos_profile_sensor_data,
            ))
        if use_rear:
            self.cloud_subscriptions.append(self.create_subscription(
                PointCloud2,
                str(self.get_parameter('rear_topic').value),
                lambda message: self._cloud_callback('rear', message),
                qos_profile_sensor_data,
            ))
        self.create_subscription(
            Odometry,
            str(self.get_parameter('input_odometry_topic').value),
            self._odometry_callback,
            20,
        )
        active = ', '.join(
            name for name, enabled in (
                ('front', use_front), ('rear', use_rear)
            ) if enabled
        )
        self.get_logger().info(
            '%s lidar registration ready; clouds use timestamp-aligned '
            '6DoF poses' % active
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
        stamp_ns = (
            int(message.header.stamp.sec) * 1_000_000_000
            + int(message.header.stamp.nanosec)
        )
        sample = _valid_pose_sample((
            stamp_ns,
            (
                pose.position.x,
                pose.position.y,
                pose.position.z,
            ),
            (
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            ),
        ))
        if sample is not None:
            if self.pose_history and stamp_ns < self.pose_history[-1][0]:
                ordered = list(self.pose_history)
                ordered.append(sample)
                ordered.sort(key=lambda item: item[0])
                self.pose_history = deque(ordered)
            else:
                self.pose_history.append(sample)
            newest_stamp = self.pose_history[-1][0]
            while (
                self.pose_history
                and newest_stamp - self.pose_history[0][0]
                > self.pose_history_duration_ns
            ):
                self.pose_history.popleft()
        self.odometry_publisher.publish(message)

    def _cloud_callback(self, name, message):
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        cloud_stamp_ns = (
            int(message.header.stamp.sec) * 1_000_000_000
            + int(message.header.stamp.nanosec)
        )
        pose = interpolate_6dof_pose(
            self.pose_history,
            cloud_stamp_ns,
            self.maximum_pose_time_error_s,
        )
        if pose is None:
            if (
                self.pose_sync_warning_ns is None
                or now_ns - self.pose_sync_warning_ns >= 5_000_000_000
            ):
                self.get_logger().warning(
                    'ignoring %s cloud without time-aligned 6DoF odometry '
                    '(stamp=%d, tolerance=%.3fs)' % (
                        name,
                        cloud_stamp_ns,
                        self.maximum_pose_time_error_s,
                    )
                )
                self.pose_sync_warning_ns = now_ns
            return
        previous = self.last_cloud_ns[name]
        if (
            previous is not None
            and now_ns >= previous
            and now_ns - previous < self.min_cloud_period_ns
        ):
            return
        self.last_cloud_ns[name] = now_ns

        # Registration must retain the complete organized layout. read_points
        # with skip_nans=True is useful for terrain filtering but would remove
        # points here and break ring/timestamp correspondence.
        complete_points = cloud_to_xyz(message) if message.is_dense else None
        if complete_points is None or complete_points.shape[0] != (
            int(message.width) * int(message.height)
        ):
            from sensor_msgs_py import point_cloud2
            structured = point_cloud2.read_points(
                message, field_names=('x', 'y', 'z'), skip_nans=False
            )
            complete_points = np.column_stack([
                structured[field] for field in ('x', 'y', 'z')
            ]).astype(np.float32, copy=False).reshape(-1, 3)
        translation, rotation = self.transforms[name]
        registered = register_sensor_points(
            complete_points,
            translation,
            rotation,
            pose[0],
            pose[1],
        )
        header = Header(frame_id=self.map_frame)
        header.stamp.sec = int(message.header.stamp.sec)
        header.stamp.nanosec = int(message.header.stamp.nanosec)
        self.cloud_publisher.publish(
            transform_cloud_xyz(message, registered, header=header)
        )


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
