"""Fail-closed visual road follower for elevated red ribbon boundaries."""

import math
from threading import Lock
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header, String
from tf2_ros import Buffer, TransformException, TransformListener

from .geometry import yaw_from_quaternion
from .pointcloud_utils import cloud_to_xyz, make_xyzi_cloud
from .red_boundary_core import (
    RedBoundaryConfig,
    FollowCommand,
    build_ground_corridor,
    guard_navigation_command,
    compute_metric_follow_command,
    detect_red_boundaries,
    extract_metric_boundary_points,
    extract_width_ranged_ribbon_tracks,
    infer_metric_boundary_pair_from_single_track,
    project_base_points_to_pixels,
    project_pixels_to_ribbon_ground,
    sample_ground_centerline,
    sample_unicycle_trajectory,
    smooth_ground_corridor,
    terrain_trajectory_status,
    transform_planar_ground_points,
)
from .registered_cloud_bridge import transform_xyz
from .ribbon_lidar_safety import (
    avoid_obstacles,
    filter_isolated_obstacle_returns,
    filter_robot_footprint_returns,
    forward_obstacle_clearance,
    lidar_stamp_is_fresh,
    standoff_reached_or_latched,
)
from .ribbon_costmap_core import fit_straight_track
from .ribbon_range_core import split_left_right_tracks


class RedBoundaryFollower(Node):
    def __init__(self):
        super().__init__('red_boundary_follower')
        self._declare_parameters()
        cv2.setNumThreads(max(
            1, int(self.get_parameter('opencv_threads').value)
        ))
        self.bridge = CvBridge()
        self.lock = Lock()
        self.latest_command = compute_metric_follow_command(None)
        self.last_image_monotonic = None
        self.consecutive_valid_frames = 0
        self.camera_intrinsics = None
        self.camera_info_frame = None
        self.terrain_map = None
        self.terrain_map_info = None
        self.last_map_monotonic = None
        self.robot_pose = None
        self.last_pose_monotonic = None
        self.metric_boundary_history = []
        self.metric_history_last_pose = None
        self.filtered_corridor = None
        self.guidance_filter_monotonic = None
        self.raw_corridor = None
        self.lidar_clouds = {}
        self.lidar_error = None
        self.emergency_latched = False
        self.standoff_latched = False
        self.last_estop_monotonic = None
        self.last_state = None
        self.nav_command = None
        self.last_nav_command_monotonic = None
        self.external_range_valid = False
        self.external_range_tracks = []
        self.external_range_stamp_ns = None
        self.external_range_monotonic = None

        output_topic = str(
            self.get_parameter('output_cmd_vel_topic').value
        )
        self.command_publisher = self.create_publisher(Twist, output_topic, 10)
        self.valid_publisher = self.create_publisher(
            Bool, '/red_boundary/tracking_valid', 10
        )
        self.perception_valid_publisher = self.create_publisher(
            Bool, '/red_boundary/perception_valid', 10
        )
        self.boundary_valid_publisher = self.create_publisher(
            Bool, '/red_boundary/boundary_valid', 10
        )
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.status_publisher = self.create_publisher(
            String, '/red_boundary/status', status_qos
        )
        self.mask_publisher = self.create_publisher(
            Image, '/red_boundary/mask', qos_profile_sensor_data
        )
        self.debug_publisher = self.create_publisher(
            Image, '/red_boundary/debug_image', qos_profile_sensor_data
        )
        self.annotated_publisher = self.create_publisher(
            Image, '/red_boundary/annotated_image', qos_profile_sensor_data
        )
        self.path_publisher = self.create_publisher(
            Path, '/red_boundary/planned_path', 2
        )
        self.boundary_cloud_publisher = self.create_publisher(
            PointCloud2, '/red_boundary/boundary_cloud', 2
        )
        self.create_subscription(
            Image,
            str(self.get_parameter('image_topic').value),
            self._image_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CameraInfo,
            str(self.get_parameter('camera_info_topic').value),
            self._camera_info_callback,
            qos_profile_sensor_data,
        )
        if str(self.get_parameter('metric_range_mode').value) == 'external':
            self.create_subscription(
                PointCloud2,
                str(self.get_parameter('external_range_cloud_topic').value),
                self._external_range_cloud_callback,
                qos_profile_sensor_data,
            )
            self.create_subscription(
                Bool,
                str(self.get_parameter('external_range_valid_topic').value),
                self._external_range_valid_callback,
                5,
            )
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            OccupancyGrid,
            str(self.get_parameter('terrain_costmap_topic').value),
            self._terrain_map_callback,
            map_qos,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter('odometry_topic').value),
            self._odometry_callback,
            20,
        )
        self.create_subscription(
            Twist,
            str(self.get_parameter('input_cmd_vel_topic').value),
            self._nav_command_callback,
            10,
        )
        self.tf_buffer = Buffer(cache_time=Duration(seconds=3.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        required_lidars = [
            str(name) for name in
            self.get_parameter('required_lidar_sensors').value
        ]
        if self.get_parameter('use_lidar_guard').value:
            if not required_lidars or any(
                name not in ('front', 'rear') for name in required_lidars
            ):
                raise ValueError(
                    'required_lidar_sensors must contain front and/or rear'
                )
            self.required_lidars = tuple(required_lidars)
            for name in self.required_lidars:
                topic = str(self.get_parameter(name + '_lidar_topic').value)
                self.create_subscription(
                    PointCloud2, topic,
                    lambda msg, sensor=name: self._lidar_callback(sensor, msg),
                    qos_profile_sensor_data,
                )
        else:
            self.required_lidars = ()
        self.create_subscription(
            Bool, str(self.get_parameter('emergency_stop_topic').value),
            self._emergency_stop_callback, 10,
        )
        frequency = float(self.get_parameter('control_rate_hz').value)
        self.create_timer(1.0 / max(frequency, 1.0), self._control_timer)
        self.get_logger().info(
            'Classical red-boundary follower ready: image=%s output=%s '
            'motion_enabled=%s fail_closed=true'
            % (
                self.get_parameter('image_topic').value,
                output_topic,
                self.get_parameter('motion_enabled').value,
            )
        )

    def _declare_parameters(self):
        self.declare_parameter(
            'image_topic', '/sentry_env_sense/camera_0/image'
        )
        self.declare_parameter(
            'camera_info_topic', '/sentry_env_sense/camera_0/camera_info'
        )
        self.declare_parameter(
            'output_cmd_vel_topic', '/navigation/dry_run/cmd_vel'
        )
        self.declare_parameter('command_mode', 'follow')
        self.declare_parameter(
            'input_cmd_vel_topic', '/ribbon_navigation/nav_cmd_vel'
        )
        self.declare_parameter('input_cmd_vel_timeout_s', 0.30)
        self.declare_parameter('nav2_vision_steering_weight', 0.70)
        self.declare_parameter(
            'allow_visual_continuation_on_nav_timeout', False
        )
        self.declare_parameter('visual_continuation_speed', 0.10)
        self.declare_parameter('straight_cruise_speed', 0.0)
        self.declare_parameter('straight_cruise_min_input_speed', 0.0)
        self.declare_parameter('straight_cruise_max_angular_speed', 0.0)
        self.declare_parameter('straight_cruise_max_curvature', 0.0)
        self.declare_parameter('straight_cruise_max_heading_error', 0.0)
        self.declare_parameter('straight_cruise_max_center_offset', 0.0)
        self.declare_parameter('terrain_costmap_topic', '/terrain_map/costmap')
        self.declare_parameter('odometry_topic', '/terrain/odometry_3d')
        self.declare_parameter('motion_enabled', False)
        self.declare_parameter('use_terrain_guard', True)
        self.declare_parameter('use_lidar_guard', False)
        self.declare_parameter('max_forward_speed', 0.0)
        self.declare_parameter('front_lidar_topic', '/front_lidar')
        self.declare_parameter('rear_lidar_topic', '/rear_lidar')
        self.declare_parameter(
            'required_lidar_sensors', ['front', 'rear']
        )
        self.declare_parameter('lidar_timeout_s', 0.50)
        self.declare_parameter('lidar_min_points', 30)
        self.declare_parameter('lidar_obstacle_min_z', 0.12)
        self.declare_parameter('lidar_obstacle_max_z', 1.30)
        self.declare_parameter('lidar_obstacle_margin', 0.20)
        self.declare_parameter('lidar_outlier_radius', 0.15)
        self.declare_parameter('lidar_outlier_min_neighbors', 3)
        self.declare_parameter('lidar_prediction_horizon', 4.0)
        self.declare_parameter('obstacle_standoff_distance', 0.0)
        self.declare_parameter('standoff_reaction_margin', 0.10)
        self.declare_parameter('standoff_command_delay_s', 0.50)
        self.declare_parameter(
            'emergency_stop_topic', '/red_boundary/emergency_stop'
        )
        self.declare_parameter('require_estop_heartbeat', False)
        self.declare_parameter('estop_heartbeat_timeout_s', 0.50)
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('image_timeout_s', 0.35)
        self.declare_parameter('terrain_timeout_s', 1.0)
        self.declare_parameter('required_consecutive_frames', 3)
        self.declare_parameter('nominal_speed', 0.25)
        self.declare_parameter('minimum_tracking_speed', 0.20)
        self.declare_parameter('max_angular_speed', 0.8)
        self.declare_parameter('lateral_gain', 0.65)
        self.declare_parameter('heading_gain', 1.1)
        self.declare_parameter('curvature_gain', 0.8)
        self.declare_parameter(
            'display_corridor_smoothing_time_constant', 0.12
        )
        self.declare_parameter('minimum_metric_confidence', 0.12)
        self.declare_parameter('metric_lookahead_distance', 1.50)
        self.declare_parameter('maximum_near_extrapolation', 2.00)
        self.declare_parameter('minimum_observed_forward', 1.20)
        self.declare_parameter('minimum_lane_width', 1.00)
        self.declare_parameter('maximum_lane_width', 5.00)
        self.declare_parameter('minimum_metric_span', 0.40)
        self.declare_parameter('maximum_fit_residual', 0.12)
        self.declare_parameter('metric_bin_size', 0.20)
        self.declare_parameter('minimum_metric_lateral_separation', 0.55)
        self.declare_parameter('minimum_metric_cluster_pixels', 2)
        self.declare_parameter('metric_polynomial_order', 2)
        self.declare_parameter('expected_lane_width', 0.0)
        self.declare_parameter('metric_history_duration_s', 20.0)
        self.declare_parameter('metric_history_rear_distance', 1.0)
        self.declare_parameter('metric_history_forward_distance', 3.0)
        self.declare_parameter('metric_history_pose_timeout_s', 0.50)
        self.declare_parameter('metric_history_max_pose_jump', 0.50)
        self.declare_parameter('metric_history_max_yaw_jump_deg', 25.0)
        self.declare_parameter('metric_recovery_history_s', 2.0)
        self.declare_parameter('metric_recovery_max_angular_speed', 0.35)
        self.declare_parameter('footprint_front', 0.45)
        self.declare_parameter('footprint_rear', 0.45)
        self.declare_parameter('footprint_half_width', 0.36)
        self.declare_parameter('boundary_safety_margin', 0.18)
        self.declare_parameter('boundary_slow_clearance', 0.35)
        self.declare_parameter('prediction_horizon', 0.80)
        self.declare_parameter('terrain_stop_distance', 0.80)
        self.declare_parameter('terrain_half_width', 0.42)
        self.declare_parameter('terrain_maximum_cost', 70)
        self.declare_parameter('allow_terrain_rotation_recovery', False)
        self.declare_parameter('terrain_rotation_recovery_horizon', 0.35)
        self.declare_parameter(
            'terrain_rotation_recovery_max_angular_speed', 0.35
        )
        self.declare_parameter(
            'allow_camera_lidar_unknown_progress', False
        )
        self.declare_parameter('unknown_progress_speed', 0.10)
        self.declare_parameter('hue_low_max', 12)
        self.declare_parameter('hue_high_min', 165)
        self.declare_parameter('saturation_min', 100)
        self.declare_parameter('value_min', 70)
        self.declare_parameter('morphology_kernel', 5)
        self.declare_parameter('hough_threshold', 24)
        self.declare_parameter('min_line_length_fraction', 0.08)
        self.declare_parameter('max_line_gap_fraction', 0.05)
        self.declare_parameter('min_vertical_span_fraction', 0.08)
        self.declare_parameter('roi_top_fraction', 0.05)
        self.declare_parameter('roi_bottom_fraction', 0.98)
        self.declare_parameter('lookahead_fraction', 0.55)
        self.declare_parameter('near_fraction', 0.88)
        self.declare_parameter('cluster_distance_fraction', 0.12)
        self.declare_parameter('min_lane_width_fraction', 0.16)
        self.declare_parameter('component_min_area_fraction', 0.0008)
        self.declare_parameter('component_min_span_fraction', 0.12)
        self.declare_parameter('component_min_aspect_ratio', 7.0)
        self.declare_parameter('publish_metric_boundaries', True)
        # external consumes calibrated stereo/depth points. It never falls
        # back to the monocular ribbon-height or tape-width projection.
        self.declare_parameter('metric_range_mode', 'monocular')
        self.declare_parameter(
            'external_range_cloud_topic',
            '/red_boundary/ranged_boundary_cloud',
        )
        self.declare_parameter(
            'external_range_valid_topic', '/red_boundary/range_valid'
        )
        self.declare_parameter('external_range_timeout_s', 0.35)
        self.declare_parameter('external_range_sync_tolerance_s', 0.25)
        self.declare_parameter('require_camera_info', True)
        self.declare_parameter('camera_pose_verified', False)
        self.declare_parameter('horizontal_fov_deg', 90.0)
        self.declare_parameter('camera_x', 0.30)
        self.declare_parameter('camera_y', 0.0)
        self.declare_parameter('camera_height', 0.65)
        self.declare_parameter('camera_roll_deg', 0.0)
        self.declare_parameter('camera_pitch_down_deg', 0.0)
        self.declare_parameter('camera_yaw_deg', 0.0)
        self.declare_parameter('ribbon_height', 1.20)
        self.declare_parameter('maximum_projection_distance', 12.0)
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('processing_width', 640)
        self.declare_parameter('opencv_threads', 1)
        self.declare_parameter('semantic_ribbon_width', 0.04)
        self.declare_parameter(
            'semantic_min_component_area_fraction', 0.0008
        )
        self.declare_parameter(
            'semantic_min_component_span_fraction', 0.12
        )
        self.declare_parameter(
            'semantic_min_component_aspect_ratio', 7.0
        )
        self.declare_parameter('semantic_sample_spacing_px', 28.0)
        self.declare_parameter('semantic_maximum_tracks', 4)
        self.declare_parameter('semantic_straight_line_only', False)
        self.declare_parameter('semantic_line_maximum_residual_m', 0.30)
        self.declare_parameter('semantic_line_minimum_span_m', 0.40)
        self.declare_parameter(
            'semantic_line_minimum_inlier_fraction', 0.60
        )

    def _detector_config(self):
        values = {}
        for name in RedBoundaryConfig.__dataclass_fields__:
            values[name] = self.get_parameter(name).value
        return RedBoundaryConfig(**values)

    def _metric_follow_command(self, corridor):
        nominal_speed = float(self.get_parameter('nominal_speed').value)
        speed_limit = float(self.get_parameter('max_forward_speed').value)
        if speed_limit > 0.0:
            nominal_speed = min(nominal_speed, speed_limit)
        return compute_metric_follow_command(
            corridor,
            nominal_speed=nominal_speed,
            minimum_tracking_speed=min(
                float(self.get_parameter('minimum_tracking_speed').value),
                nominal_speed,
            ),
            max_angular_speed=float(
                self.get_parameter('max_angular_speed').value
            ),
            lateral_gain=float(self.get_parameter('lateral_gain').value),
            heading_gain=float(self.get_parameter('heading_gain').value),
            curvature_gain=float(
                self.get_parameter('curvature_gain').value
            ),
            minimum_confidence=float(
                self.get_parameter('minimum_metric_confidence').value
            ),
            footprint_front=float(
                self.get_parameter('footprint_front').value
            ),
            footprint_rear=float(
                self.get_parameter('footprint_rear').value
            ),
            footprint_half_width=float(
                self.get_parameter('footprint_half_width').value
            ),
            boundary_safety_margin=float(
                self.get_parameter('boundary_safety_margin').value
            ),
            boundary_slow_clearance=float(
                self.get_parameter('boundary_slow_clearance').value
            ),
            prediction_horizon=float(
                self.get_parameter('prediction_horizon').value
            ),
        )

    def _camera_info_callback(self, message):
        if len(message.k) == 9 and message.k[0] > 0 and message.k[4] > 0:
            with self.lock:
                self.camera_intrinsics = (
                    float(message.k[0]),
                    float(message.k[4]),
                    float(message.k[2]),
                    float(message.k[5]),
                    int(message.width),
                    int(message.height),
                )
                self.camera_info_frame = message.header.frame_id

    def _external_range_valid_callback(self, message):
        with self.lock:
            self.external_range_valid = bool(message.data)
            if not self.external_range_valid:
                self.external_range_tracks = []
                self.external_range_stamp_ns = None
                self.external_range_monotonic = None

    def _external_range_cloud_callback(self, message):
        expected_frame = str(
            self.get_parameter('base_frame').value
        ).lstrip('/')
        if message.header.frame_id.lstrip('/') != expected_frame:
            self.get_logger().warning(
                'Ignoring ranged ribbon cloud in frame %s (expected %s)'
                % (message.header.frame_id, expected_frame),
                throttle_duration_sec=5.0,
            )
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
        for track_id in np.unique(intensity[np.isfinite(intensity)]):
            points = xyz[np.isclose(intensity, track_id)]
            if points.shape[0] >= 2:
                tracks.append(np.ascontiguousarray(
                    points, dtype=np.float32
                ))
        stamp_ns = (
            int(message.header.stamp.sec) * 1_000_000_000
            + int(message.header.stamp.nanosec)
        )
        if tracks and stamp_ns > 0:
            with self.lock:
                self.external_range_tracks = tracks
                self.external_range_stamp_ns = stamp_ns
                self.external_range_monotonic = time.monotonic()

    def _terrain_map_callback(self, message):
        expected = int(message.info.width) * int(message.info.height)
        if expected <= 0 or len(message.data) != expected:
            return
        costs = np.asarray(message.data, dtype=np.int16).reshape(
            int(message.info.height), int(message.info.width)
        )
        with self.lock:
            self.terrain_map = costs
            self.terrain_map_info = message.info
            self.last_map_monotonic = time.monotonic()

    def _odometry_callback(self, message):
        position = message.pose.pose.position
        yaw = yaw_from_quaternion(message.pose.pose.orientation)
        with self.lock:
            self.robot_pose = (position.x, position.y, yaw)
            self.last_pose_monotonic = time.monotonic()

    def _nav_command_callback(self, message):
        with self.lock:
            self.nav_command = (message.linear.x, message.angular.z)
            self.last_nav_command_monotonic = time.monotonic()

    def _emergency_stop_callback(self, message):
        with self.lock:
            self.last_estop_monotonic = time.monotonic()
            if message.data:
                self.emergency_latched = True

    def _lidar_callback(self, sensor, message):
        frame = message.header.frame_id.lstrip('/')
        target = str(self.get_parameter('base_frame').value).lstrip('/')
        now_ns = self.get_clock().now().nanoseconds
        stamp_ns = (
            int(message.header.stamp.sec) * 1_000_000_000
            + int(message.header.stamp.nanosec)
        )
        timeout = float(self.get_parameter('lidar_timeout_s').value)
        if not frame or not lidar_stamp_is_fresh(
            stamp_ns, now_ns, timeout
        ):
            with self.lock:
                self.lidar_clouds.pop(sensor, None)
                self.lidar_error = 'lidar_stamp_invalid_or_stale'
            return
        try:
            points = cloud_to_xyz(message)
            if points.shape[0] < int(
                self.get_parameter('lidar_min_points').value
            ):
                raise ValueError('insufficient lidar points')
            if frame != target:
                transform = self.tf_buffer.lookup_transform(
                    target, frame, Time.from_msg(
                        message.header.stamp
                    ), timeout=Duration(seconds=0.02),
                ).transform
                origin = transform.translation
                rotation = transform.rotation
                points = transform_xyz(
                    points,
                    (origin.x, origin.y, origin.z),
                    (rotation.x, rotation.y, rotation.z, rotation.w),
                )
        except (TransformException, ValueError) as error:
            with self.lock:
                self.lidar_clouds.pop(sensor, None)
                self.lidar_error = 'lidar_transform_or_data_invalid'
            self.get_logger().warning(
                'Ignoring %s lidar: %s' % (sensor, error),
                throttle_duration_sec=5.0,
            )
            return
        minimum_z = float(
            self.get_parameter('lidar_obstacle_min_z').value
        )
        maximum_z = float(
            self.get_parameter('lidar_obstacle_max_z').value
        )
        obstacles = np.ascontiguousarray(points[
            (points[:, 2] >= minimum_z)
            & (points[:, 2] <= maximum_z)
        ])
        obstacles = filter_robot_footprint_returns(
            obstacles,
            float(self.get_parameter('footprint_front').value),
            float(self.get_parameter('footprint_rear').value),
            float(self.get_parameter('footprint_half_width').value),
        )
        obstacles = filter_isolated_obstacle_returns(
            obstacles,
            float(self.get_parameter('lidar_outlier_radius').value),
            int(self.get_parameter('lidar_outlier_min_neighbors').value),
        )
        with self.lock:
            self.lidar_clouds[sensor] = (
                obstacles, time.monotonic(), stamp_ns
            )
            self.lidar_error = None

    def _image_callback(self, message):
        try:
            with self.lock:
                camera_frame = self.camera_info_frame
            if camera_frame and camera_frame != message.header.frame_id:
                self._set_image_failure('camera_info_frame_mismatch')
                return
            image = self.bridge.imgmsg_to_cv2(
                message, desired_encoding='bgr8'
            )
            processing_width = int(
                self.get_parameter('processing_width').value
            )
            if processing_width > 0 and image.shape[1] > processing_width:
                scale = processing_width / float(image.shape[1])
                image = cv2.resize(
                    image,
                    (processing_width, int(round(image.shape[0] * scale))),
                    interpolation=cv2.INTER_AREA,
                )
            mask, observation = detect_red_boundaries(
                image, self._detector_config()
            )
            if str(self.get_parameter('metric_range_mode').value) == 'external':
                (
                    command,
                    _boundary_points,
                    corridor,
                    intrinsics,
                    raw_corridor,
                    semantic_tracks,
                ) = self._build_external_metric_command(
                    observation,
                    image.shape[1],
                    image.shape[0],
                    int(message.header.stamp.sec) * 1_000_000_000
                    + int(message.header.stamp.nanosec),
                )
            else:
                (
                    command,
                    _boundary_points,
                    corridor,
                    intrinsics,
                    raw_corridor,
                ) = self._build_metric_command(
                    observation, mask, image.shape[1], image.shape[0]
                )
                semantic_tracks = extract_width_ranged_ribbon_tracks(
                    mask,
                    intrinsics,
                    ribbon_width=float(
                        self.get_parameter('semantic_ribbon_width').value
                    ),
                    camera_x=float(self.get_parameter('camera_x').value),
                    camera_y=float(self.get_parameter('camera_y').value),
                    camera_yaw=math.radians(float(
                        self.get_parameter('camera_yaw_deg').value
                    )),
                    minimum_component_area_fraction=float(
                        self.get_parameter(
                            'semantic_min_component_area_fraction'
                        ).value
                    ),
                    minimum_component_span_fraction=float(
                        self.get_parameter(
                            'semantic_min_component_span_fraction'
                        ).value
                    ),
                    minimum_component_aspect_ratio=float(
                        self.get_parameter(
                            'semantic_min_component_aspect_ratio'
                        ).value
                    ),
                    sample_spacing_px=float(
                        self.get_parameter(
                            'semantic_sample_spacing_px'
                        ).value
                    ),
                    maximum_forward_distance=float(
                        self.get_parameter(
                            'maximum_projection_distance'
                        ).value
                    ),
                    maximum_tracks=int(
                        self.get_parameter('semantic_maximum_tracks').value
                    ),
                )
            if self.get_parameter('semantic_straight_line_only').value:
                fitted_tracks = [
                    fit_straight_track(
                        track,
                        maximum_residual_m=float(self.get_parameter(
                            'semantic_line_maximum_residual_m'
                        ).value),
                        minimum_span_m=float(self.get_parameter(
                            'semantic_line_minimum_span_m'
                        ).value),
                        minimum_inlier_fraction=float(self.get_parameter(
                            'semantic_line_minimum_inlier_fraction'
                        ).value),
                    )
                    for track in semantic_tracks
                ]
                semantic_tracks = [
                    track for track in fitted_tracks
                    if track.shape[0] >= 2
                ]
        except (
            CvBridgeError, ValueError, TypeError, np.linalg.LinAlgError
        ) as error:
            self._set_image_failure('image_error')
            self.get_logger().warning(
                'Ignoring invalid camera frame: %s' % error,
                throttle_duration_sec=5.0,
            )
            return

        with self.lock:
            self.last_image_monotonic = time.monotonic()
            self.latest_command = command
            self.raw_corridor = raw_corridor
            if command.safe:
                self.consecutive_valid_frames += 1
            else:
                self.consecutive_valid_frames = 0
            history_size = len(self.metric_boundary_history)
        if raw_corridor is not None and not command.safe:
            self.get_logger().warning(
                'Rejected metric corridor: reason=%s history=%d '
                'left=(a=%.3f m=%.3f b=%.3f x=[%.2f,%.2f]) '
                'right=(a=%.3f m=%.3f b=%.3f x=[%.2f,%.2f]) '
                'offset=%.3f heading=%.3f width=%.3f'
                % (
                    command.reason,
                    history_size,
                    raw_corridor.left.curvature,
                    raw_corridor.left.slope,
                    raw_corridor.left.intercept,
                    raw_corridor.left.x_min,
                    raw_corridor.left.x_max,
                    raw_corridor.right.curvature,
                    raw_corridor.right.slope,
                    raw_corridor.right.intercept,
                    raw_corridor.right.x_min,
                    raw_corridor.right.x_max,
                    raw_corridor.center_offset,
                    raw_corridor.heading_error,
                    raw_corridor.minimum_width,
                ),
                throttle_duration_sec=5.0,
            )
        self._publish_images(
            message,
            image,
            mask,
            observation,
            command,
            corridor,
            intrinsics,
        )
        self._publish_planned_path(message, corridor)
        boundary_valid = bool(semantic_tracks)
        self.boundary_valid_publisher.publish(Bool(data=boundary_valid))
        if boundary_valid:
            self._publish_metric_boundaries(message, semantic_tracks)

    def _set_image_failure(self, reason):
        self._reset_guidance_filter()
        self.boundary_valid_publisher.publish(Bool(data=False))
        with self.lock:
            self.last_image_monotonic = time.monotonic()
            self.latest_command = compute_metric_follow_command(None)
            self.consecutive_valid_frames = 0
            self.latest_command = type(self.latest_command)(
                0.0, 0.0, False, reason
            )
            self.raw_corridor = None

    def _reset_guidance_filter(self):
        self.filtered_corridor = None
        self.guidance_filter_monotonic = None

    def _stabilize_corridor(self, corridor):
        now = time.monotonic()
        previous_time = self.guidance_filter_monotonic
        elapsed = None if previous_time is None else now - previous_time
        if (
            self.filtered_corridor is None
            or elapsed is None
            or elapsed <= 0.0
            or elapsed > float(self.get_parameter('image_timeout_s').value)
        ):
            filtered = corridor
        else:
            time_constant = float(
                self.get_parameter(
                    'display_corridor_smoothing_time_constant'
                ).value
            )
            weight = (
                1.0 if time_constant <= 0.0
                else 1.0 - math.exp(-elapsed / time_constant)
            )
            filtered = smooth_ground_corridor(
                self.filtered_corridor, corridor, weight
            )
        self.filtered_corridor = filtered
        self.guidance_filter_monotonic = now
        return filtered

    @staticmethod
    def _draw_projected_polyline(image, pixels, color, thickness):
        if pixels.shape[0] < 2:
            return
        height, width = image.shape[:2]
        visible = (
            (pixels[:, 0] >= -width)
            & (pixels[:, 0] <= 2 * width)
            & (pixels[:, 1] >= -height)
            & (pixels[:, 1] <= 2 * height)
        )
        pixels = pixels[visible]
        if pixels.shape[0] < 2:
            return
        polyline = np.rint(pixels).astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(image, [polyline], False, color, thickness, cv2.LINE_AA)

    def _project_ground_points(self, points, intrinsics):
        return project_base_points_to_pixels(
            points,
            intrinsics,
            (
                self.get_parameter('camera_x').value,
                self.get_parameter('camera_y').value,
                self.get_parameter('camera_height').value,
            ),
            camera_roll=math.radians(
                float(self.get_parameter('camera_roll_deg').value)
            ),
            camera_pitch_down=math.radians(
                float(self.get_parameter('camera_pitch_down_deg').value)
            ),
            camera_yaw=math.radians(
                float(self.get_parameter('camera_yaw_deg').value)
            ),
        )

    def _draw_metric_paths(self, debug, corridor, command, intrinsics):
        if corridor is None:
            return
        camera_x = float(self.get_parameter('camera_x').value)
        centerline = sample_ground_centerline(
            corridor,
            camera_x + 0.08,
            float(self.get_parameter('maximum_projection_distance').value),
            64,
        )
        if centerline.shape[0] < 2:
            return
        center_pixels = self._project_ground_points(
            np.column_stack((
                centerline[:, 0], centerline[:, 1],
                np.zeros(centerline.shape[0]),
            )),
            intrinsics,
        )
        self._draw_projected_polyline(
            debug, center_pixels, (0, 255, 0), 4
        )

        end_x = float(centerline[-1, 0])
        if command.linear_x <= 1e-4:
            return
        target_forward = min(end_x, camera_x + 1.0)
        display_horizon = max(
            float(self.get_parameter('prediction_horizon').value),
            target_forward / command.linear_x,
        )
        if abs(command.angular_z) > 1e-3:
            display_horizon = min(
                display_horizon, 1.2 / abs(command.angular_z)
            )
        trajectory = sample_unicycle_trajectory(
            command.linear_x,
            command.angular_z,
            display_horizon,
            prediction_step=max(0.05, display_horizon / 80.0),
        )
        ground_trajectory = np.column_stack((
            trajectory[:, 0],
            trajectory[:, 1],
            np.zeros(trajectory.shape[0]),
        ))
        command_pixels = self._project_ground_points(
            ground_trajectory, intrinsics
        )
        self._draw_projected_polyline(
            debug, command_pixels, (255, 0, 255), 3
        )

    def _publish_planned_path(self, source, corridor):
        path = Path()
        path.header = Header(
            stamp=source.header.stamp,
            frame_id=str(self.get_parameter('base_frame').value),
        )
        if corridor is not None:
            centerline = sample_ground_centerline(
                corridor,
                float(self.get_parameter('camera_x').value) + 0.08,
                float(
                    self.get_parameter('maximum_projection_distance').value
                ),
                64,
            )
            for x, y, yaw in centerline:
                pose = PoseStamped()
                pose.header = path.header
                pose.pose.position.x = float(x)
                pose.pose.position.y = float(y)
                pose.pose.orientation.z = math.sin(float(yaw) * 0.5)
                pose.pose.orientation.w = math.cos(float(yaw) * 0.5)
                path.poses.append(pose)
        self.path_publisher.publish(path)

    @staticmethod
    def _draw_legend(debug):
        entries = (
            ('red segmentation', (0, 0, 255)),
            ('ribbon pixel edge', (255, 255, 255)),
            ('left/right detection', (0, 255, 255)),
            ('metric center path', (0, 255, 0)),
            ('command rollout', (255, 0, 255)),
        )
        height = 24 + 20 * len(entries)
        width = 217
        left = max(8, (debug.shape[1] - width) // 2)
        overlay = debug.copy()
        cv2.rectangle(
            overlay,
            (left, 66),
            (left + width, 66 + height),
            (0, 0, 0),
            -1,
        )
        cv2.addWeighted(overlay, 0.62, debug, 0.38, 0.0, debug)
        for index, (label, color) in enumerate(entries):
            y = 86 + 20 * index
            cv2.line(
                debug,
                (left + 10, y - 4),
                (left + 32, y - 4),
                color,
                4,
                cv2.LINE_AA,
            )
            cv2.putText(
                debug,
                label,
                (left + 40, y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.42,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )

    def _publish_images(
        self,
        source,
        image,
        mask,
        observation,
        command,
        corridor,
        intrinsics,
    ):
        mask_message = self.bridge.cv2_to_imgmsg(mask, encoding='mono8')
        mask_message.header = source.header
        self.mask_publisher.publish(mask_message)
        debug = image.copy()
        selected = mask > 0
        if np.any(selected):
            red = np.zeros_like(debug)
            red[:, :, 2] = 255
            debug[selected] = cv2.addWeighted(
                debug, 0.45, red, 0.55, 0.0
            )[selected]
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )
            contours = [
                contour for contour in contours
                if cv2.contourArea(contour) >= 12.0
            ]
            cv2.drawContours(
                debug, contours, -1, (255, 255, 255), 2, cv2.LINE_AA
            )
        if observation is not None:
            for boundary, color in (
                (observation.left, (0, 255, 255)),
                (observation.right, (255, 255, 0)),
            ):
                start = (
                    int(round(boundary.x_at(boundary.y_min))),
                    int(round(boundary.y_min)),
                )
                end = (
                    int(round(boundary.x_at(boundary.y_max))),
                    int(round(boundary.y_max)),
                )
                cv2.line(debug, start, end, color, 3, cv2.LINE_AA)
            y = int(round(observation.lookahead_y))
            center = 0.5 * (
                observation.left.x_at(y) + observation.right.x_at(y)
            )
            cv2.circle(debug, (int(round(center)), y), 7, (0, 255, 0), -1)
        self._draw_metric_paths(debug, corridor, command, intrinsics)
        reason = command.reason
        stamp = source.header.stamp
        stamp_text = '%d.%09d' % (stamp.sec, stamp.nanosec)
        frame_text = source.header.frame_id or '<unset>'
        overlay = debug.copy()
        cv2.rectangle(overlay, (0, 0), (debug.shape[1], 62), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.62, debug, 0.38, 0.0, debug)
        cv2.putText(
            debug,
            '%s  vision cmd: v=%.3f m/s  w=%+.3f rad/s'
            % (reason, command.linear_x, command.angular_z),
            (12, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 255, 0)
            if reason in (
                'tracking_metric_corridor', 'metric_corridor_recovery'
            ) else (0, 0, 255),
            2,
            cv2.LINE_AA,
        )
        cv2.putText(
            debug,
            'camera stamp=%s  frame=%s' % (stamp_text, frame_text),
            (12, 50),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        self._draw_legend(debug)
        debug_message = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
        debug_message.header = source.header
        self.debug_publisher.publish(debug_message)
        self.annotated_publisher.publish(debug_message)

    def _intrinsics_for_image(self, width, height):
        with self.lock:
            intrinsics = self.camera_intrinsics
        if intrinsics is not None:
            fx, fy, cx, cy, calibration_width, calibration_height = intrinsics
            if calibration_width > 0 and calibration_height > 0:
                scale_x = float(width) / calibration_width
                scale_y = float(height) / calibration_height
                return (
                    fx * scale_x,
                    fy * scale_y,
                    cx * scale_x,
                    cy * scale_y,
                ), True
            return intrinsics[:4], True
        horizontal_fov = math.radians(
            float(self.get_parameter('horizontal_fov_deg').value)
        )
        focal = 0.5 * width / math.tan(0.5 * horizontal_fov)
        return (focal, focal, 0.5 * width, 0.5 * height), False

    def _project_boundary(self, boundary, intrinsics):
        return project_pixels_to_ribbon_ground(
            boundary.sample_pixels(48),
            intrinsics,
            (
                self.get_parameter('camera_x').value,
                self.get_parameter('camera_y').value,
                self.get_parameter('camera_height').value,
            ),
            float(self.get_parameter('ribbon_height').value),
            camera_roll=math.radians(
                float(self.get_parameter('camera_roll_deg').value)
            ),
            camera_pitch_down=math.radians(
                float(self.get_parameter('camera_pitch_down_deg').value)
            ),
            camera_yaw=math.radians(
                float(self.get_parameter('camera_yaw_deg').value)
            ),
            maximum_forward_distance=float(
                self.get_parameter('maximum_projection_distance').value
            ),
        )

    def _external_tracks_for_stamp(self, image_stamp_ns):
        with self.lock:
            valid = self.external_range_valid
            tracks = [track.copy() for track in self.external_range_tracks]
            range_stamp_ns = self.external_range_stamp_ns
            received = self.external_range_monotonic
        if not valid or not tracks or received is None or range_stamp_ns is None:
            return []
        if time.monotonic() - received > float(
            self.get_parameter('external_range_timeout_s').value
        ):
            return []
        tolerance_ns = int(round(
            float(self.get_parameter(
                'external_range_sync_tolerance_s'
            ).value) * 1e9
        ))
        if image_stamp_ns <= 0 or abs(image_stamp_ns - range_stamp_ns) > tolerance_ns:
            return []
        return tracks

    def _build_external_metric_command(
        self, observation, image_width, image_height, image_stamp_ns
    ):
        intrinsics, calibrated = self._intrinsics_for_image(
            image_width, image_height
        )
        tracks = self._external_tracks_for_stamp(image_stamp_ns)
        left_points, right_points = split_left_right_tracks(
            tracks,
            minimum_points=max(
                3,
                int(self.get_parameter(
                    'minimum_metric_cluster_pixels'
                ).value),
            ),
        )
        if left_points.shape[0] == 0 or right_points.shape[0] == 0:
            self._reset_guidance_filter()
            empty = (left_points, right_points)
            return (
                FollowCommand(
                    0.0, 0.0, False, 'external_range_unavailable'
                ),
                empty,
                None,
                intrinsics,
                None,
                [],
            )
        left_points, right_points = self._metric_points_with_history(
            left_points, right_points
        )
        polynomial_order = int(
            self.get_parameter('metric_polynomial_order').value
        )
        if min(left_points.shape[0], right_points.shape[0]) < 4:
            polynomial_order = 1
        result = self._finish_metric_command(
            observation,
            left_points,
            right_points,
            intrinsics,
            calibrated,
            polynomial_order,
        )
        return (*result, tracks)

    def _build_metric_command(
        self, observation, mask, image_width, image_height
    ):
        intrinsics, calibrated = self._intrinsics_for_image(
            image_width, image_height
        )
        left_points, right_points = extract_metric_boundary_points(
            mask,
            intrinsics,
            (
                self.get_parameter('camera_x').value,
                self.get_parameter('camera_y').value,
                self.get_parameter('camera_height').value,
            ),
            float(self.get_parameter('ribbon_height').value),
            camera_roll=math.radians(
                float(self.get_parameter('camera_roll_deg').value)
            ),
            camera_pitch_down=math.radians(
                float(self.get_parameter('camera_pitch_down_deg').value)
            ),
            camera_yaw=math.radians(
                float(self.get_parameter('camera_yaw_deg').value)
            ),
            maximum_forward_distance=float(
                self.get_parameter('maximum_projection_distance').value
            ),
            longitudinal_bin_size=float(
                self.get_parameter('metric_bin_size').value
            ),
            minimum_lateral_separation=float(
                self.get_parameter(
                    'minimum_metric_lateral_separation'
                ).value
            ),
            minimum_cluster_pixels=int(
                self.get_parameter('minimum_metric_cluster_pixels').value
            ),
            expected_lane_width=float(
                self.get_parameter('expected_lane_width').value
            ),
        )
        polynomial_order = int(
            self.get_parameter('metric_polynomial_order').value
        )
        expected_lane_width = float(
            self.get_parameter('expected_lane_width').value
        )
        minimum_metric_points = 3 if expected_lane_width > 0.0 else 4
        if (
            (
                left_points.shape[0] < minimum_metric_points
                or right_points.shape[0] < minimum_metric_points
            )
            and observation is not None
        ):
            left_points = self._project_boundary(
                observation.left, intrinsics
            )
            right_points = self._project_boundary(
                observation.right, intrinsics
            )
            polynomial_order = 1
        if (
            left_points.shape[0] < minimum_metric_points
            or right_points.shape[0] < minimum_metric_points
        ) and expected_lane_width > 0.0:
            left_points, right_points = (
                infer_metric_boundary_pair_from_single_track(
                    mask,
                    intrinsics,
                    (
                        self.get_parameter('camera_x').value,
                        self.get_parameter('camera_y').value,
                        self.get_parameter('camera_height').value,
                    ),
                    float(self.get_parameter('ribbon_height').value),
                    expected_lane_width,
                    camera_roll=math.radians(float(
                        self.get_parameter('camera_roll_deg').value
                    )),
                    camera_pitch_down=math.radians(float(
                        self.get_parameter('camera_pitch_down_deg').value
                    )),
                    camera_yaw=math.radians(float(
                        self.get_parameter('camera_yaw_deg').value
                    )),
                    maximum_forward_distance=float(
                        self.get_parameter(
                            'maximum_projection_distance'
                        ).value
                    ),
                    longitudinal_bin_size=float(
                        self.get_parameter('metric_bin_size').value
                    ),
                    minimum_lateral_separation=float(
                        self.get_parameter(
                            'minimum_metric_lateral_separation'
                        ).value
                    ),
                    minimum_cluster_pixels=int(
                        self.get_parameter(
                            'minimum_metric_cluster_pixels'
                        ).value
                    ),
                )
            )
        if min(left_points.shape[0], right_points.shape[0]) < 4:
            polynomial_order = 1
        recovery_only = (
            left_points.shape[0] < minimum_metric_points
            or right_points.shape[0] < minimum_metric_points
        )
        if recovery_only:
            left_points, right_points = (
                self._metric_points_from_recent_history()
            )
            polynomial_order = 1
        else:
            left_points, right_points = self._metric_points_with_history(
                left_points, right_points
            )
        return self._finish_metric_command(
            None if recovery_only else observation,
            left_points,
            right_points,
            intrinsics,
            calibrated,
            polynomial_order,
            recovery_only=recovery_only,
        )

    def _finish_metric_command(
        self,
        observation,
        left_points,
        right_points,
        intrinsics,
        calibrated,
        polynomial_order,
        recovery_only=False,
    ):
        boundary_points = (left_points, right_points)
        support_confidence = min(
            1.0,
            min(left_points.shape[0], right_points.shape[0])
            * float(self.get_parameter('metric_bin_size').value)
            / max(
                float(
                    self.get_parameter('minimum_observed_forward').value
                ),
                1e-6,
            ),
        )
        image_confidence = (
            observation.confidence
            if observation is not None else support_confidence
        )
        image_confidence = max(image_confidence, 0.5 * support_confidence)
        raw_corridor = build_ground_corridor(
            left_points,
            right_points,
            image_confidence,
            lookahead_x=float(
                self.get_parameter('metric_lookahead_distance').value
            ),
            maximum_near_extrapolation=float(
                self.get_parameter('maximum_near_extrapolation').value
            ),
            minimum_observed_forward=float(
                self.get_parameter('minimum_observed_forward').value
            ),
            minimum_lane_width=float(
                self.get_parameter('minimum_lane_width').value
            ),
            maximum_lane_width=float(
                self.get_parameter('maximum_lane_width').value
            ),
            minimum_longitudinal_span=float(
                self.get_parameter('minimum_metric_span').value
            ),
            maximum_fit_residual=float(
                self.get_parameter('maximum_fit_residual').value
            ),
            polynomial_order=polynomial_order,
        )
        if self.get_parameter('require_camera_info').value and not calibrated:
            self._reset_guidance_filter()
            return FollowCommand(
                0.0, 0.0, False, 'camera_calibration_required'
            ), boundary_points, raw_corridor, intrinsics, None
        if not self.get_parameter('camera_pose_verified').value:
            self._reset_guidance_filter()
            return FollowCommand(
                0.0, 0.0, False, 'camera_pose_unverified'
            ), boundary_points, raw_corridor, intrinsics, None
        if raw_corridor is None:
            self._reset_guidance_filter()
            return (
                self._metric_follow_command(None),
                boundary_points,
                None,
                intrinsics,
                None,
            )
        display_corridor = self._stabilize_corridor(raw_corridor)
        command = self._metric_follow_command(raw_corridor)
        if recovery_only and command.safe:
            command = FollowCommand(
                0.0,
                float(np.clip(
                    command.angular_z,
                    -float(self.get_parameter(
                        'metric_recovery_max_angular_speed'
                    ).value),
                    float(self.get_parameter(
                        'metric_recovery_max_angular_speed'
                    ).value),
                )),
                True,
                'metric_corridor_reacquire',
            )
        return (
            command,
            boundary_points,
            display_corridor,
            intrinsics,
            raw_corridor,
        )

    @staticmethod
    def _compress_metric_track(points, bin_size):
        points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
        if points.shape[0] == 0:
            return points
        bins = np.floor(points[:, 0] / max(bin_size, 1e-3)).astype(
            np.int64
        )
        compressed = []
        for bin_id in np.unique(bins):
            samples = points[bins == bin_id]
            compressed.append((
                float(np.median(samples[:, 0])),
                float(np.median(samples[:, 1])),
                0.0,
            ))
        return np.ascontiguousarray(compressed, dtype=np.float32)

    def _metric_points_with_history(self, left_points, right_points):
        """Add odometry-aligned observations behind the forward camera."""
        expected_lane_width = float(
            self.get_parameter('expected_lane_width').value
        )
        minimum_samples = 3 if expected_lane_width > 0.0 else 4
        if (
            left_points.shape[0] < minimum_samples
            or right_points.shape[0] < minimum_samples
        ):
            return left_points, right_points
        now = time.monotonic()
        with self.lock:
            pose = self.robot_pose
            pose_time = self.last_pose_monotonic
            history = list(self.metric_boundary_history)
            last_pose = self.metric_history_last_pose
        pose_timeout = float(
            self.get_parameter('metric_history_pose_timeout_s').value
        )
        if (
            pose is None or pose_time is None
            or now - pose_time > pose_timeout
        ):
            with self.lock:
                self.metric_boundary_history = []
                self.metric_history_last_pose = None
            return left_points, right_points

        if last_pose is not None:
            translation = math.hypot(
                pose[0] - last_pose[0], pose[1] - last_pose[1]
            )
            yaw_delta = abs(math.atan2(
                math.sin(pose[2] - last_pose[2]),
                math.cos(pose[2] - last_pose[2]),
            ))
            if (
                translation > float(
                    self.get_parameter('metric_history_max_pose_jump').value
                )
                or yaw_delta > math.radians(float(
                    self.get_parameter(
                        'metric_history_max_yaw_jump_deg'
                    ).value
                ))
            ):
                history = []

        history.append((
            now,
            transform_planar_ground_points(left_points, pose),
            transform_planar_ground_points(right_points, pose),
        ))
        duration = float(
            self.get_parameter('metric_history_duration_s').value
        )
        history = [
            item for item in history if now - item[0] <= duration
        ]
        with self.lock:
            self.metric_boundary_history = history
            self.metric_history_last_pose = pose

        minimum_x = -float(
            self.get_parameter('metric_history_rear_distance').value
        )
        maximum_x = float(
            self.get_parameter('metric_history_forward_distance').value
        )

        def local_history(index):
            tracks = [
                transform_planar_ground_points(item[index], pose, inverse=True)
                for item in history
            ]
            points = np.vstack(tracks)
            keep = (
                (points[:, 0] >= minimum_x)
                & (points[:, 0] <= maximum_x)
            )
            points = points[keep]
            return self._compress_metric_track(
                points,
                0.5 * float(self.get_parameter('metric_bin_size').value),
            )

        return local_history(1), local_history(2)

    def _metric_points_from_recent_history(self):
        """Transform a short, still-local boundary history into the body frame."""
        now = time.monotonic()
        maximum_age = max(
            0.0,
            float(self.get_parameter('metric_recovery_history_s').value),
        )
        with self.lock:
            pose = self.robot_pose
            pose_time = self.last_pose_monotonic
            history = [
                item for item in self.metric_boundary_history
                if now - item[0] <= maximum_age
            ]
        if (
            pose is None or pose_time is None or not history
            or now - pose_time > float(self.get_parameter(
                'metric_history_pose_timeout_s'
            ).value)
        ):
            empty = np.empty((0, 3), dtype=np.float32)
            return empty, empty.copy()
        minimum_x = -float(
            self.get_parameter('metric_history_rear_distance').value
        )
        maximum_x = float(
            self.get_parameter('metric_history_forward_distance').value
        )

        def local_history(index):
            points = np.vstack([
                transform_planar_ground_points(item[index], pose, inverse=True)
                for item in history
            ])
            points = points[
                (points[:, 0] >= minimum_x) & (points[:, 0] <= maximum_x)
            ]
            return self._compress_metric_track(
                points,
                0.5 * float(self.get_parameter('metric_bin_size').value),
            )

        return local_history(1), local_history(2)

    def _publish_metric_boundaries(self, source, boundary_tracks):
        if not self.get_parameter('publish_metric_boundaries').value:
            return
        tracks = [
            np.asarray(track, dtype=np.float32).reshape(-1, 3)
            for track in boundary_tracks if np.asarray(track).size
        ]
        if not tracks:
            return
        points = np.vstack(tracks)
        intensity = np.concatenate([
            np.full(track.shape[0], index + 1, dtype=np.float32)
            for index, track in enumerate(tracks)
        ])
        header = Header(
            stamp=source.header.stamp,
            frame_id=str(self.get_parameter('base_frame').value),
        )
        self.boundary_cloud_publisher.publish(
            make_xyzi_cloud(header, points, intensity)
        )

    def _terrain_guard_reason(
        self,
        now,
        command,
        prediction_horizon=None,
        allow_initial_occupied=False,
    ):
        if not self.get_parameter('use_terrain_guard').value:
            return None
        with self.lock:
            costs = self.terrain_map
            info = self.terrain_map_info
            map_time = self.last_map_monotonic
            pose = self.robot_pose
            pose_time = self.last_pose_monotonic
        timeout = float(self.get_parameter('terrain_timeout_s').value)
        if costs is None or info is None or pose is None:
            return 'waiting_for_terrain_guard'
        if (
            map_time is None or pose_time is None
            or now - map_time > timeout or now - pose_time > timeout
        ):
            return 'terrain_guard_stale'
        status = terrain_trajectory_status(
            costs,
            float(info.resolution),
            float(info.origin.position.x),
            float(info.origin.position.y),
            pose[0],
            pose[1],
            pose[2],
            command.linear_x,
            command.angular_z,
            float(self.get_parameter('terrain_stop_distance').value),
            float(self.get_parameter('footprint_front').value),
            float(self.get_parameter('footprint_rear').value),
            max(
                float(self.get_parameter('terrain_half_width').value),
                float(self.get_parameter('footprint_half_width').value),
            ),
            int(self.get_parameter('terrain_maximum_cost').value),
            (
                float(self.get_parameter('prediction_horizon').value)
                if prediction_horizon is None
                else float(prediction_horizon)
            ),
            allow_initial_occupied,
        )
        if status == 'clear':
            return None
        if status == 'blocked':
            return 'terrain_ahead_blocked'
        return 'terrain_ahead_unknown'

    def _terrain_safe_nav2_recovery(
        self,
        now,
        raw_corridor,
        nav_command,
        vision_linear,
        vision_angular,
        configured_guidance_weight,
    ):
        """Reduce visual steering only when its command arc leaves safe terrain."""
        tried_weights = []
        for weight in (0.5 * configured_guidance_weight, 0.0):
            if any(abs(weight - tried) < 1e-6 for tried in tried_weights):
                continue
            tried_weights.append(weight)
            candidate = guard_navigation_command(
                raw_corridor,
                nav_command[0],
                nav_command[1],
                footprint_front=float(
                    self.get_parameter('footprint_front').value
                ),
                footprint_rear=float(
                    self.get_parameter('footprint_rear').value
                ),
                footprint_half_width=float(
                    self.get_parameter('footprint_half_width').value
                ),
                safety_margin=float(
                    self.get_parameter('boundary_safety_margin').value
                ),
                prediction_horizon=float(
                    self.get_parameter('prediction_horizon').value
                ),
                max_forward_speed=float(
                    self.get_parameter('max_forward_speed').value
                ),
                max_angular_speed=float(
                    self.get_parameter('max_angular_speed').value
                ),
                guidance_angular_z=vision_angular,
                guidance_weight=weight,
                straight_cruise_speed=float(
                    self.get_parameter('straight_cruise_speed').value
                ),
                straight_cruise_min_input_speed=float(
                    self.get_parameter(
                        'straight_cruise_min_input_speed'
                    ).value
                ),
                straight_cruise_max_angular_speed=float(
                    self.get_parameter(
                        'straight_cruise_max_angular_speed'
                    ).value
                ),
                straight_cruise_max_curvature=float(
                    self.get_parameter(
                        'straight_cruise_max_curvature'
                    ).value
                ),
                straight_cruise_max_heading_error=float(
                    self.get_parameter(
                        'straight_cruise_max_heading_error'
                    ).value
                ),
                straight_cruise_max_center_offset=float(
                    self.get_parameter(
                        'straight_cruise_max_center_offset'
                    ).value
                ),
            )
            if candidate.safe and self._terrain_guard_reason(
                now, candidate
            ) is None:
                return FollowCommand(
                    candidate.linear_x,
                    candidate.angular_z,
                    True,
                    'nav2_terrain_steering_recovery',
                )

        visual_speed = min(
            max(0.0, float(vision_linear)),
            max(0.0, float(self.get_parameter(
                'visual_continuation_speed'
            ).value)),
        )
        if visual_speed > 0.0:
            candidate = guard_navigation_command(
                raw_corridor,
                visual_speed,
                vision_angular,
                footprint_front=float(
                    self.get_parameter('footprint_front').value
                ),
                footprint_rear=float(
                    self.get_parameter('footprint_rear').value
                ),
                footprint_half_width=float(
                    self.get_parameter('footprint_half_width').value
                ),
                safety_margin=float(
                    self.get_parameter('boundary_safety_margin').value
                ),
                prediction_horizon=float(
                    self.get_parameter('prediction_horizon').value
                ),
                max_forward_speed=float(
                    self.get_parameter('max_forward_speed').value
                ),
                max_angular_speed=float(
                    self.get_parameter('max_angular_speed').value
                ),
            )
            if candidate.safe and self._terrain_guard_reason(
                now, candidate, allow_initial_occupied=True
            ) is None:
                return FollowCommand(
                    candidate.linear_x,
                    candidate.angular_z,
                    True,
                    'nav2_terrain_visual_recovery',
                )
        if not bool(self.get_parameter(
            'allow_terrain_rotation_recovery'
        ).value):
            return None

        # A forward arc may intersect the inside of a bend even though a
        # short in-place alignment is safe. Re-evaluate after every increment.
        recovery_horizon = max(0.05, float(self.get_parameter(
            'terrain_rotation_recovery_horizon'
        ).value))
        recovery_max_angular = min(
            float(self.get_parameter('max_angular_speed').value),
            max(0.0, float(self.get_parameter(
                'terrain_rotation_recovery_max_angular_speed'
            ).value)),
        )
        tried_weights = []
        for weight in (1.0, configured_guidance_weight, 0.0):
            if any(abs(weight - tried) < 1e-6 for tried in tried_weights):
                continue
            tried_weights.append(weight)
            candidate = guard_navigation_command(
                raw_corridor,
                0.0,
                nav_command[1],
                footprint_front=float(
                    self.get_parameter('footprint_front').value
                ),
                footprint_rear=float(
                    self.get_parameter('footprint_rear').value
                ),
                footprint_half_width=float(
                    self.get_parameter('footprint_half_width').value
                ),
                safety_margin=float(
                    self.get_parameter('boundary_safety_margin').value
                ),
                prediction_horizon=recovery_horizon,
                max_forward_speed=float(
                    self.get_parameter('max_forward_speed').value
                ),
                max_angular_speed=recovery_max_angular,
                guidance_angular_z=vision_angular,
                guidance_weight=weight,
            )
            if (
                candidate.safe
                and abs(candidate.angular_z) >= 0.08
                and self._terrain_guard_reason(
                    now,
                    candidate,
                    prediction_horizon=recovery_horizon,
                    allow_initial_occupied=True,
                ) is None
            ):
                return FollowCommand(
                    0.0,
                    candidate.angular_z,
                    True,
                    'nav2_terrain_rotation_recovery',
                )
        return None

    def _control_timer(self):
        now = time.monotonic()
        with self.lock:
            command = self.latest_command
            raw_corridor = self.raw_corridor
            image_time = self.last_image_monotonic
            valid_frames = self.consecutive_valid_frames
            emergency_latched = self.emergency_latched
            standoff_latched = self.standoff_latched
            last_estop = self.last_estop_monotonic
            lidar_clouds = dict(self.lidar_clouds)
            lidar_error = self.lidar_error
            nav_command = self.nav_command
            nav_command_time = self.last_nav_command_monotonic
        perception_safe = (
            command.safe
            and raw_corridor is not None
            and command.reason != 'metric_corridor_reacquire'
        )
        command_mode = str(self.get_parameter('command_mode').value)
        recovery_only = False
        vision_angular = None
        guidance_weight = 0.0
        vision_linear = command.linear_x
        if command_mode not in ('follow', 'nav2_guard'):
            command = FollowCommand(0.0, 0.0, False, 'invalid_command_mode')
        elif command_mode == 'nav2_guard':
            if (
                nav_command is None
                or nav_command_time is None
                or now - nav_command_time > float(
                    self.get_parameter('input_cmd_vel_timeout_s').value
                )
            ):
                visual_continuation = (
                    bool(self.get_parameter(
                        'allow_visual_continuation_on_nav_timeout'
                    ).value)
                    and command.safe
                    and raw_corridor is not None
                )
                if visual_continuation:
                    speed = min(
                        max(0.0, command.linear_x),
                        max(0.0, float(self.get_parameter(
                            'visual_continuation_speed'
                        ).value)),
                    )
                    command = FollowCommand(
                        speed,
                        command.angular_z,
                        True,
                        'visual_continuation_nav_timeout',
                    )
                    nav_command = (command.linear_x, command.angular_z)
                    vision_angular = command.angular_z
                    guidance_weight = 1.0
                else:
                    command = FollowCommand(
                        0.0, 0.0, False, 'nav2_command_timeout'
                    )
            elif command.safe:
                recovery_only = (
                    command.reason == 'metric_corridor_reacquire'
                )
                vision_angular = command.angular_z
                guidance_weight = (
                    0.0 if recovery_only else float(
                        self.get_parameter(
                            'nav2_vision_steering_weight'
                        ).value
                    )
                )
                command = guard_navigation_command(
                    raw_corridor,
                    0.0 if recovery_only else nav_command[0],
                    vision_angular if recovery_only else nav_command[1],
                    footprint_front=float(
                        self.get_parameter('footprint_front').value
                    ),
                    footprint_rear=float(
                        self.get_parameter('footprint_rear').value
                    ),
                    footprint_half_width=float(
                        self.get_parameter('footprint_half_width').value
                    ),
                    safety_margin=float(
                        self.get_parameter('boundary_safety_margin').value
                    ),
                    prediction_horizon=float(
                        self.get_parameter('prediction_horizon').value
                    ),
                    max_forward_speed=float(
                        self.get_parameter('max_forward_speed').value
                    ),
                    max_angular_speed=float(
                        self.get_parameter('max_angular_speed').value
                    ),
                    guidance_angular_z=(
                        None if recovery_only else vision_angular
                    ),
                    guidance_weight=(
                        guidance_weight
                    ),
                    straight_cruise_speed=float(
                        self.get_parameter('straight_cruise_speed').value
                    ),
                    straight_cruise_min_input_speed=float(
                        self.get_parameter(
                            'straight_cruise_min_input_speed'
                        ).value
                    ),
                    straight_cruise_max_angular_speed=float(
                        self.get_parameter(
                            'straight_cruise_max_angular_speed'
                        ).value
                    ),
                    straight_cruise_max_curvature=float(
                        self.get_parameter(
                            'straight_cruise_max_curvature'
                        ).value
                    ),
                    straight_cruise_max_heading_error=float(
                        self.get_parameter(
                            'straight_cruise_max_heading_error'
                        ).value
                    ),
                    straight_cruise_max_center_offset=float(
                        self.get_parameter(
                            'straight_cruise_max_center_offset'
                        ).value
                    ),
                )
                if recovery_only and command.safe:
                    command = FollowCommand(
                        command.linear_x,
                        command.angular_z,
                        True,
                        'metric_corridor_reacquire',
                    )
        reason = command.reason
        allowed = command.safe
        if emergency_latched:
            allowed = False
            reason = 'emergency_stop_latched'
        elif standoff_latched:
            allowed = False
            reason = 'obstacle_standoff_reached'
        elif (
            self.get_parameter('use_lidar_guard').value
            and float(self.get_parameter('max_forward_speed').value) <= 0.0
        ):
            allowed = False
            reason = 'speed_limit_required_for_lidar_guard'
        elif self.get_parameter('require_estop_heartbeat').value and (
            last_estop is None or now - last_estop > float(
                self.get_parameter('estop_heartbeat_timeout_s').value
            )
        ):
            allowed = False
            reason = 'emergency_stop_heartbeat_missing'
        elif not self.get_parameter('motion_enabled').value:
            allowed = False
            reason = 'motion_disabled'
        elif (
            image_time is None
            or now - image_time
            > float(self.get_parameter('image_timeout_s').value)
        ):
            allowed = False
            reason = 'camera_timeout'
        elif not command.safe:
            allowed = False
            reason = command.reason
        elif valid_frames < int(
            self.get_parameter('required_consecutive_frames').value
        ):
            allowed = False
            reason = 'confirming_boundaries'
        if allowed and (
            command.linear_x > 0.0 or abs(command.angular_z) > 0.0
        ):
            terrain_reason = self._terrain_guard_reason(now, command)
            if (
                terrain_reason is not None
                and command_mode == 'nav2_guard'
                and not recovery_only
                and raw_corridor is not None
                and nav_command is not None
                and vision_angular is not None
            ):
                terrain_recovery = self._terrain_safe_nav2_recovery(
                    now,
                    raw_corridor,
                    nav_command,
                    vision_linear,
                    vision_angular,
                    guidance_weight,
                )
                if terrain_recovery is not None:
                    command = terrain_recovery
                    terrain_reason = None
            if (
                terrain_reason == 'terrain_ahead_unknown'
                and bool(self.get_parameter(
                    'allow_camera_lidar_unknown_progress'
                ).value)
                and self.get_parameter('use_lidar_guard').value
                and command.linear_x > 0.0
            ):
                command = FollowCommand(
                    min(
                        command.linear_x,
                        max(0.0, float(self.get_parameter(
                            'unknown_progress_speed'
                        ).value)),
                    ),
                    command.angular_z,
                    True,
                    'camera_lidar_unknown_progress',
                )
                terrain_reason = None
            if terrain_reason is not None:
                allowed = False
                reason = terrain_reason
            else:
                reason = command.reason
        if allowed and self.get_parameter('use_lidar_guard').value:
            timeout = float(self.get_parameter('lidar_timeout_s').value)
            if any(
                sensor not in lidar_clouds
                or now - lidar_clouds[sensor][1] > timeout
                for sensor in self.required_lidars
            ):
                allowed = False
                reason = lidar_error or 'lidar_missing_or_stale'
            else:
                points = np.concatenate([
                    lidar_clouds[sensor][0]
                    for sensor in self.required_lidars
                ])
                front = float(self.get_parameter('footprint_front').value)
                rear = float(self.get_parameter('footprint_rear').value)
                half_width = float(
                    self.get_parameter('footprint_half_width').value
                )
                margin = float(
                    self.get_parameter('lidar_obstacle_margin').value
                )
                standoff = float(
                    self.get_parameter('obstacle_standoff_distance').value
                )
                stopping_buffer = float(
                    self.get_parameter('standoff_reaction_margin').value
                ) + command.linear_x * (
                    timeout + float(
                        self.get_parameter('standoff_command_delay_s').value
                    )
                )
                clearance = math.inf
                if standoff > 0.0:
                    clearance = forward_obstacle_clearance(
                        points, raw_corridor, front, half_width, margin,
                        maximum_distance=standoff + stopping_buffer,
                    )
                if standoff_reached_or_latched(
                    standoff_latched, clearance, standoff,
                    stopping_buffer,
                ):
                    with self.lock:
                        self.standoff_latched = True
                    allowed = False
                    reason = 'obstacle_standoff_reached'
                else:
                    command = avoid_obstacles(
                        command, raw_corridor, points,
                        front=front,
                        rear=rear,
                        half_width=half_width,
                        boundary_margin=float(
                            self.get_parameter('boundary_safety_margin').value
                        ),
                        obstacle_margin=margin,
                        horizon=float(
                            self.get_parameter(
                                'lidar_prediction_horizon'
                            ).value
                        ),
                        max_angular_speed=float(
                            self.get_parameter('max_angular_speed').value
                        ),
                        rotation_horizon=float(self.get_parameter(
                            'terrain_rotation_recovery_horizon'
                        ).value),
                    )
                    allowed = command.safe
                    reason = command.reason

        output = Twist()
        if allowed:
            speed_limit = float(
                self.get_parameter('max_forward_speed').value
            )
            output.linear.x = min(
                command.linear_x, speed_limit
            ) if speed_limit > 0.0 else command.linear_x
            output.angular.z = command.angular_z
        self.command_publisher.publish(output)
        self.valid_publisher.publish(Bool(data=allowed))
        self.perception_valid_publisher.publish(Bool(data=(
            perception_safe
            and image_time is not None
            and now - image_time <= float(
                self.get_parameter('image_timeout_s').value
            )
            and valid_frames >= int(
                self.get_parameter('required_consecutive_frames').value
            )
        )))
        if reason != self.last_state:
            self.last_state = reason
            self.status_publisher.publish(String(data=reason))
            self.get_logger().info('red boundary state: %s' % reason)

    def stop(self):
        if rclpy.ok():
            self.command_publisher.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = RedBoundaryFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
