"""Lightweight local-sensing terrain simulator for the standalone demo."""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import Header

from .geometry import quaternion_from_euler
from .pointcloud_utils import make_xyzi_cloud


LEG_PREFIXES = ('FL', 'FR', 'HL', 'HR')


def terrain_height(x, y):
    """Demo terrain with a traversable ramp, steps, roughness and a pit."""
    x = np.asarray(x)
    y = np.asarray(y)
    z = np.zeros(np.broadcast(x, y).shape, dtype=np.float32)

    ramp_progress = np.clip((x - 2.0) / 3.0, 0.0, 1.0)
    ramp_band = np.abs(y) < 1.6
    z += np.where(
        ramp_band,
        ramp_progress * (3.0 * math.tan(math.radians(18.0))),
        0.0,
    ).astype(np.float32)

    step_patch = (x > -4.0) & (x < -1.5) & (y < -2.0) & (y > -5.0)
    z += np.where(step_patch, 0.25, 0.0).astype(np.float32)

    rough_patch = (x > -4.5) & (x < -1.5) & (y > 2.0) & (y < 5.0)
    rough = 0.035 * np.sin(11.0 * x) * np.sin(9.0 * y)
    z += np.where(rough_patch, rough, 0.0).astype(np.float32)

    steep_patch = (x > 6.0) & (x < 7.5) & (y > 2.0) & (y < 5.0)
    z += np.where(
        steep_patch,
        (x - 6.0) * math.tan(math.radians(42.0)),
        0.0,
    ).astype(np.float32)

    pit = (x - 4.5) ** 2 + (y + 3.0) ** 2 < 0.85 ** 2
    z = np.where(pit, -1.0, z)
    return z


def red_boundary_course_height(x, y):
    """Height of the ramp and upper deck in the red-ribbon course."""
    x = np.asarray(x)
    y = np.asarray(y)
    in_course = (np.abs(x - 6.0) <= 1.5) & (y >= 9.0)
    height = np.where(
        in_course,
        np.clip((y - 9.0) / 4.0, 0.0, 1.0),
        0.0,
    ).astype(np.float32)
    return float(height) if height.ndim == 0 else height


def build_red_boundary_course_points(spacing):
    """Sample only the drivable ribbon corridor, including turn and ramp."""
    spacing = float(spacing)

    def rectangular_patch(x_min, x_max, y_min, y_max):
        x_values = np.arange(x_min, x_max + 0.5 * spacing, spacing)
        y_values = np.arange(y_min, y_max + 0.5 * spacing, spacing)
        x_grid, y_grid = np.meshgrid(x_values, y_values)
        return np.column_stack((
            x_grid.ravel(),
            y_grid.ravel(),
            red_boundary_course_height(x_grid, y_grid).ravel(),
        ))

    incoming = rectangular_patch(-10.0, 2.0, -1.0, 1.0)
    outgoing = rectangular_patch(5.0, 7.0, 4.0, 9.0)
    ramp = rectangular_patch(5.0, 7.0, 9.0, 13.0)
    platform = rectangular_patch(5.0, 7.0, 13.0, 21.0)

    # The centerline turns left around (2, 4), from east to north. Sampling an
    # annular sector preserves the two-metre corridor width at the bend.
    radius_values = np.arange(3.0, 5.0 + 0.5 * spacing, spacing)
    angular_step = max(spacing / 5.0, math.radians(0.5))
    angles = np.arange(
        -0.5 * math.pi, 0.0 + 0.5 * angular_step, angular_step
    )
    radius_grid, angle_grid = np.meshgrid(radius_values, angles)
    turn_x = 2.0 + radius_grid * np.cos(angle_grid)
    turn_y = 4.0 + radius_grid * np.sin(angle_grid)
    turn = np.column_stack((
        turn_x.ravel(), turn_y.ravel(), np.zeros(turn_x.size),
    ))

    points = np.vstack((incoming, turn, outgoing, ramp, platform))
    # Joins overlap intentionally. Quantized de-duplication avoids biasing the
    # elevation cells at those joins without eroding their measured coverage.
    quantized = np.round(points[:, :2] / spacing).astype(np.int64)
    _, unique_indices = np.unique(quantized, axis=0, return_index=True)
    return np.ascontiguousarray(
        points[np.sort(unique_indices)].astype(np.float32)
    )


def build_world_points(spacing, terrain_profile='demo'):
    if terrain_profile == 'red_boundary_course':
        return build_red_boundary_course_points(spacing)
    if terrain_profile != 'demo':
        raise ValueError('unknown terrain profile: ' + str(terrain_profile))
    coordinates = np.arange(-12.0, 12.0 + spacing, spacing)
    x, y = np.meshgrid(coordinates, coordinates)
    ground = np.column_stack((x.ravel(), y.ravel(), terrain_height(x, y).ravel()))

    wall_y, wall_z = np.meshgrid(
        np.arange(-5.0, -1.8, spacing),
        np.arange(0.0, 1.3, spacing),
    )
    wall = np.column_stack((
        np.full(wall_y.size, -0.2), wall_y.ravel(), wall_z.ravel()
    ))

    roof_x, roof_y = np.meshgrid(
        np.arange(-0.8, 1.0, spacing),
        np.arange(3.2, 5.0, spacing),
    )
    roof = np.column_stack((
        roof_x.ravel(), roof_y.ravel(), np.full(roof_x.size, 1.05)
    ))
    post_z = np.arange(0.0, 1.05, spacing)
    posts = np.concatenate([
        np.column_stack((
            np.full(post_z.size, x_corner),
            np.full(post_z.size, y_corner),
            post_z,
        ))
        for x_corner in (-0.8, 0.9)
        for y_corner in (3.2, 4.9)
    ])
    return np.ascontiguousarray(
        np.concatenate((ground, wall, roof, posts)).astype(np.float32)
    )


class TerrainSimulator(Node):
    def __init__(self):
        super().__init__('terrain_simulator')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('odometry_topic', '/Odometry')
        self.declare_parameter('cloud_topic', '/cloud_registered')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('pose_child_frame', 'fastlio_pose')
        self.declare_parameter('sensor_range', 7.0)
        self.declare_parameter('cloud_period', 0.35)
        self.declare_parameter('surface_spacing', 0.10)
        self.declare_parameter('max_linear_speed', 0.8)
        self.declare_parameter('max_angular_speed', 1.2)
        self.declare_parameter('initial_x', -6.0)
        self.declare_parameter('initial_y', 0.0)
        self.declare_parameter('initial_yaw', 0.0)

        self.map_frame = self.get_parameter('map_frame').value
        self.pose_child_frame = self.get_parameter('pose_child_frame').value
        self.sensor_range = float(self.get_parameter('sensor_range').value)
        self.x = float(self.get_parameter('initial_x').value)
        self.y = float(self.get_parameter('initial_y').value)
        self.yaw = float(self.get_parameter('initial_yaw').value)
        self.linear = 0.0
        self.angular = 0.0
        self.gait_phase = 0.0
        self.world_points = build_world_points(
            float(self.get_parameter('surface_spacing').value)
        )
        self.last_update = self.get_clock().now()
        self.odom_pub = self.create_publisher(
            Odometry, self.get_parameter('odometry_topic').value, 20
        )
        self.cloud_pub = self.create_publisher(
            PointCloud2,
            self.get_parameter('cloud_topic').value,
            2,
        )
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_subscription(
            Twist,
            self.get_parameter('cmd_vel_topic').value,
            self._cmd_vel_callback,
            10,
        )
        self.create_timer(0.02, self._integrate)
        self.create_timer(
            float(self.get_parameter('cloud_period').value),
            self._publish_cloud,
        )
        self.get_logger().info(
            'Terrain simulator publishes only %.1f m local sensor coverage'
            % self.sensor_range
        )

    def _cmd_vel_callback(self, message):
        max_linear = float(self.get_parameter('max_linear_speed').value)
        max_angular = float(self.get_parameter('max_angular_speed').value)
        self.linear = float(np.clip(message.linear.x, -max_linear, max_linear))
        self.angular = float(
            np.clip(message.angular.z, -max_angular, max_angular)
        )

    def _integrate(self):
        now = self.get_clock().now()
        dt = min(max((now - self.last_update).nanoseconds * 1e-9, 0.0), 0.1)
        self.last_update = now
        self.x += self.linear * math.cos(self.yaw) * dt
        self.y += self.linear * math.sin(self.yaw) * dt
        self.yaw += self.angular * dt
        self.gait_phase += abs(self.linear) * dt * 7.0
        self._publish_odometry(now.to_msg())
        self._publish_joints(now.to_msg())

    def _pose(self):
        sample = 0.08
        z = float(terrain_height(self.x, self.y))
        dz_dx = float(
            terrain_height(self.x + sample, self.y)
            - terrain_height(self.x - sample, self.y)
        ) / (2.0 * sample)
        dz_dy = float(
            terrain_height(self.x, self.y + sample)
            - terrain_height(self.x, self.y - sample)
        ) / (2.0 * sample)
        forward = dz_dx * math.cos(self.yaw) + dz_dy * math.sin(self.yaw)
        lateral = -dz_dx * math.sin(self.yaw) + dz_dy * math.cos(self.yaw)
        roll = math.atan(lateral)
        pitch = -math.atan(forward)
        return z, quaternion_from_euler(roll, pitch, self.yaw)

    def _publish_odometry(self, stamp):
        z, quaternion = self._pose()
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = self.map_frame
        message.child_frame_id = self.pose_child_frame
        message.pose.pose.position.x = self.x
        message.pose.pose.position.y = self.y
        message.pose.pose.position.z = z
        message.pose.pose.orientation.x = quaternion[0]
        message.pose.pose.orientation.y = quaternion[1]
        message.pose.pose.orientation.z = quaternion[2]
        message.pose.pose.orientation.w = quaternion[3]
        message.twist.twist.linear.x = self.linear
        message.twist.twist.angular.z = self.angular
        message.pose.covariance[0] = 0.0025
        message.pose.covariance[7] = 0.0025
        message.pose.covariance[14] = 0.0064
        message.pose.covariance[21] = 0.0012
        message.pose.covariance[28] = 0.0012
        message.pose.covariance[35] = 0.0025
        self.odom_pub.publish(message)

    def _publish_joints(self, stamp):
        message = JointState()
        message.header.stamp = stamp
        speed_scale = min(abs(self.linear) / 0.4, 1.0)
        for index, prefix in enumerate(LEG_PREFIXES):
            phase_offset = 0.0 if index in (0, 3) else math.pi
            wave = math.sin(self.gait_phase + phase_offset) * speed_scale
            message.name.extend([
                f'{prefix}_HipX_joint',
                f'{prefix}_HipY_joint',
                f'{prefix}_Knee_joint',
            ])
            side = 1.0 if prefix in ('FL', 'HL') else -1.0
            message.position.extend([
                side * 0.06,
                -0.72 + 0.16 * wave,
                1.42 - 0.22 * wave,
            ])
        self.joint_pub.publish(message)

    def _publish_cloud(self):
        delta_x = self.world_points[:, 0] - self.x
        delta_y = self.world_points[:, 1] - self.y
        visible = delta_x ** 2 + delta_y ** 2 <= self.sensor_range ** 2
        points = self.world_points[visible]
        stamp = self.get_clock().now().to_msg()
        header = Header(stamp=stamp, frame_id=self.map_frame)
        height_intensity = points[:, 2] if points.size else None
        self.cloud_pub.publish(
            make_xyzi_cloud(header, points, height_intensity)
        )


def main(args=None):
    rclpy.init(args=args)
    node = TerrainSimulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
