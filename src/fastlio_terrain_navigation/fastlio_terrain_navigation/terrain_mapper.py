"""Build persistent 2.5D terrain layers from a registered FAST-LIO cloud."""

from collections import deque
from dataclasses import replace
import math
from threading import Lock

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32MultiArray, Header, MultiArrayDimension
from std_srvs.srv import Trigger

try:
    from grid_map_msgs.msg import GridMap, GridMapInfo
except ImportError:  # Keep Nav2 usable when the optional overlay is absent.
    GridMap = None
    GridMapInfo = None

from .pointcloud_utils import cloud_to_xyz, make_xyzi_cloud
from .terrain_mapping_core import (
    ElevationGrid,
    LETHAL_COST,
    TerrainLimits,
    adaptive_radius_outlier_filter,
    geometry_filter,
    quaternion_rotation_matrix,
    voxel_downsample,
)


def stamp_nanoseconds(stamp):
    """Convert a ROS builtin time message to an integer timestamp."""
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def pose_sample_for_stamp(history, stamp_ns, tolerance_ns):
    """Return the nearest timestamped 6DoF pose within the allowed error."""
    if not history:
        return None
    if stamp_ns <= 0:
        return history[-1][1], history[-1][2]
    sample = min(history, key=lambda item: abs(item[0] - stamp_ns))
    if abs(sample[0] - stamp_ns) > tolerance_ns:
        return None
    return sample[1], sample[2]


class TerrainMapper(Node):
    def __init__(self):
        super().__init__('terrain_mapper')
        self.declare_parameter('input_cloud_topic', '/cloud_registered')
        self.declare_parameter('odometry_topic', '/terrain/odometry_3d')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('resolution', 0.10)
        self.declare_parameter('width', 400)
        self.declare_parameter('height', 400)
        self.declare_parameter('origin_x', -20.0)
        self.declare_parameter('origin_y', -20.0)
        self.declare_parameter('voxel_leaf_size', 0.08)
        self.declare_parameter('outlier_min_neighbors', 2)
        self.declare_parameter('outlier_base_radius', 0.10)
        self.declare_parameter('outlier_range_ratio', 0.015)
        self.declare_parameter('min_range', 0.35)
        self.declare_parameter('max_range', 12.0)
        self.declare_parameter('min_relative_z', -2.0)
        self.declare_parameter('max_relative_z', 2.5)
        self.declare_parameter('self_filter_radius', 0.45)
        self.declare_parameter('footprint_fill_radius', 0.43)
        self.declare_parameter('footprint_length', 0.68)
        self.declare_parameter('footprint_width', 0.60)
        self.declare_parameter('footprint_fill_sample_radius', 1.50)
        self.declare_parameter('footprint_escape_slope_margin_deg', 3.0)
        self.declare_parameter('terrain_interpolation_radius', 0.40)
        self.declare_parameter('sensor_offset_x', 0.0)
        self.declare_parameter('sensor_offset_y', 0.0)
        self.declare_parameter('sensor_offset_z', 0.826)
        self.declare_parameter('pose_sync_tolerance_s', 0.20)
        self.declare_parameter('max_slope_deg', 35.0)
        self.declare_parameter('max_step_height', 0.35)
        self.declare_parameter('max_roughness', 0.08)
        self.declare_parameter('overhang_min_span', 0.45)
        self.declare_parameter('overhang_evidence_threshold', 4)
        self.declare_parameter('overhang_hit_increment', 3)
        self.declare_parameter('overhang_decay_per_cloud', 1)
        self.declare_parameter('overhang_evidence_max', 60)
        self.declare_parameter('gradient_discontinuity', 0.15)
        self.declare_parameter('slope_window_radius_cells', 2)
        self.declare_parameter('slope_height_noise_tolerance', 0.0)
        self.declare_parameter('min_points_per_cell', 1)
        self.declare_parameter('publish_every_n_clouds', 1)
        self.declare_parameter('publish_grid_map_every_n_clouds', 1)
        self.declare_parameter('publish_grid_map', True)
        self.declare_parameter('grid_map_topic', '/terrain_map/grid_map')
        self.declare_parameter('ribbon_mask_topic', '/terrain_map/ribbon_mask')

        self.map_frame = self.get_parameter('map_frame').value
        self.limits = self._limits_from_parameters()
        self.grid = self._new_grid()
        self.red_boundary = np.zeros(
            (self.grid.height, self.grid.width), dtype=bool
        )
        self.robot_position = np.zeros(3, dtype=np.float32)
        self.body_to_map_rotation = np.eye(3, dtype=np.float32)
        self.sensor_position = self._sensor_offset()
        self.pose_received = False
        self.warned_waiting_for_odometry = False
        self.last_pose_sync_warning_ns = -5_000_000_000
        self.pose_history = deque(maxlen=250)
        self.pose_lock = Lock()
        self.cloud_count = 0
        self.cloud_callback_group = MutuallyExclusiveCallbackGroup()
        self.pose_callback_group = MutuallyExclusiveCallbackGroup()
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cloud_subscription_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        cloud_publish_qos = QoSProfile(depth=1)
        self.raw_pub = self.create_publisher(
            PointCloud2, '/terrain_map/raw_cloud', cloud_publish_qos
        )
        self.filtered_pub = self.create_publisher(
            PointCloud2, '/terrain_map/filtered_cloud', cloud_publish_qos
        )
        self.voxel_pub = self.create_publisher(
            PointCloud2, '/terrain_map/voxel_cloud', cloud_publish_qos
        )
        self.denoised_pub = self.create_publisher(
            PointCloud2, '/terrain_map/denoised_cloud', cloud_publish_qos
        )
        # Backward-compatible alias used by the web point-cloud snapshot.
        self.downsampled_pub = self.create_publisher(
            PointCloud2, '/terrain_map/downsampled_cloud', cloud_publish_qos
        )
        self.obstacle_pub = self.create_publisher(
            PointCloud2, '/terrain_map/obstacle_cloud', cloud_publish_qos
        )
        self.layer_publishers = {
            name: self.create_publisher(
                PointCloud2, f'/terrain_map/{name}', map_qos
            )
            for name in ('elevation', 'slope', 'roughness', 'step',
                         'overhang', 'cliff', 'red_boundary')
        }
        self.costmap_pub = self.create_publisher(
            OccupancyGrid, '/terrain_map/costmap', map_qos
        )
        self.grid_map_pub = None
        if self.get_parameter('publish_grid_map').value:
            if GridMap is None:
                self.get_logger().warning(
                    'grid_map_msgs is unavailable; source '
                    'scripts/setup_grid_map_overlay.bash to enable '
                    'GridMap output'
                )
            else:
                self.grid_map_pub = self.create_publisher(
                    GridMap,
                    self.get_parameter('grid_map_topic').value,
                    map_qos,
                )
        self.mask_publishers = {
            name: self.create_publisher(
                OccupancyGrid, f'/terrain_map/{name}_mask', map_qos
            )
            for name in ('overhang', 'cliff', 'red_boundary')
        }
        self.create_subscription(
            PointCloud2,
            self.get_parameter('input_cloud_topic').value,
            self._cloud_callback,
            cloud_subscription_qos,
            callback_group=self.cloud_callback_group,
        )
        self.create_subscription(
            Odometry,
            self.get_parameter('odometry_topic').value,
            self._odometry_callback,
            50,
            callback_group=self.pose_callback_group,
        )
        self.create_subscription(
            OccupancyGrid,
            self.get_parameter('ribbon_mask_topic').value,
            self._ribbon_mask_callback,
            map_qos,
            callback_group=self.cloud_callback_group,
        )
        self.create_service(
            Trigger,
            '/terrain_mapper/reset',
            self._reset_map_callback,
            callback_group=self.cloud_callback_group,
        )
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.get_logger().info(
            'FAST-LIO terrain mapper ready: slope <= %.1f deg, step <= %.2f m'
            % (self.limits.max_slope_deg, self.limits.max_step_height)
        )

    def _new_grid(self):
        return ElevationGrid(
            resolution=self.get_parameter('resolution').value,
            width=self.get_parameter('width').value,
            height=self.get_parameter('height').value,
            origin_x=self.get_parameter('origin_x').value,
            origin_y=self.get_parameter('origin_y').value,
            limits=self.limits,
        )

    def _reset_map_callback(self, _request, response):
        self.grid = self._new_grid()
        self.red_boundary = np.zeros(
            (self.grid.height, self.grid.width), dtype=bool
        )
        self.cloud_count = 0
        header = Header(
            stamp=self.get_clock().now().to_msg(),
            frame_id=self.map_frame,
        )
        self._publish_map(header)
        response.success = True
        response.message = 'terrain map reset; waiting for new lidar data'
        self.get_logger().info(response.message)
        return response

    def _ribbon_mask_callback(self, message):
        """Align the camera/lidar ribbon mask with the persistent 2.5D map."""
        expected = int(message.info.width) * int(message.info.height)
        if expected <= 0 or len(message.data) != expected:
            self.get_logger().warning('Ignoring malformed ribbon mask')
            return
        if (
            message.header.frame_id
            and message.header.frame_id != self.map_frame
        ):
            self.get_logger().warning(
                'Ignoring ribbon mask in frame %s (expected %s)' % (
                    message.header.frame_id, self.map_frame,
                )
            )
            return
        source = np.asarray(message.data, dtype=np.int16).reshape(
            int(message.info.height), int(message.info.width)
        ) > 0
        aligned = np.zeros_like(self.red_boundary)
        same_geometry = (
            int(message.info.width) == self.grid.width
            and int(message.info.height) == self.grid.height
            and math.isclose(
                float(message.info.resolution), self.grid.resolution,
                rel_tol=0.0, abs_tol=1e-6,
            )
            and math.isclose(
                float(message.info.origin.position.x), self.grid.origin_x,
                rel_tol=0.0, abs_tol=1e-6,
            )
            and math.isclose(
                float(message.info.origin.position.y), self.grid.origin_y,
                rel_tol=0.0, abs_tol=1e-6,
            )
        )
        if same_geometry:
            aligned[:] = source
        else:
            rows, columns = np.nonzero(source)
            if rows.size:
                source_resolution = float(message.info.resolution)
                world_x = (
                    float(message.info.origin.position.x)
                    + (columns + 0.5) * source_resolution
                )
                world_y = (
                    float(message.info.origin.position.y)
                    + (rows + 0.5) * source_resolution
                )
                target_columns = np.floor(
                    (world_x - self.grid.origin_x) / self.grid.resolution
                ).astype(np.int32)
                target_rows = np.floor(
                    (world_y - self.grid.origin_y) / self.grid.resolution
                ).astype(np.int32)
                valid = (
                    (target_columns >= 0)
                    & (target_columns < self.grid.width)
                    & (target_rows >= 0)
                    & (target_rows < self.grid.height)
                )
                aligned[target_rows[valid], target_columns[valid]] = True
        self.red_boundary = aligned

    def _limits_from_parameters(self):
        return TerrainLimits(
            max_slope_deg=float(
                self.get_parameter('max_slope_deg').value
            ),
            max_step_height=float(
                self.get_parameter('max_step_height').value
            ),
            max_roughness=float(
                self.get_parameter('max_roughness').value
            ),
            overhang_min_span=float(
                self.get_parameter('overhang_min_span').value
            ),
            overhang_evidence_threshold=int(
                self.get_parameter(
                    'overhang_evidence_threshold'
                ).value
            ),
            overhang_hit_increment=int(
                self.get_parameter('overhang_hit_increment').value
            ),
            overhang_decay_per_cloud=int(
                self.get_parameter('overhang_decay_per_cloud').value
            ),
            overhang_evidence_max=int(
                self.get_parameter('overhang_evidence_max').value
            ),
            gradient_discontinuity=float(
                self.get_parameter('gradient_discontinuity').value
            ),
            slope_window_radius_cells=int(
                self.get_parameter('slope_window_radius_cells').value
            ),
            slope_height_noise_tolerance=float(
                self.get_parameter(
                    'slope_height_noise_tolerance'
                ).value
            ),
            min_points_per_cell=int(
                self.get_parameter('min_points_per_cell').value
            ),
        )

    def _on_set_parameters(self, parameters):
        limit_names = set(TerrainLimits.__dataclass_fields__)
        updates = {
            parameter.name: parameter.value
            for parameter in parameters
            if parameter.name in limit_names
        }
        if not updates:
            return SetParametersResult(successful=True)
        candidate = replace(self.limits, **updates)
        if not (0.0 < candidate.max_slope_deg < 90.0):
            return SetParametersResult(
                successful=False, reason='max_slope_deg must be in (0, 90)'
            )
        positive = (
            candidate.max_step_height,
            candidate.max_roughness,
            candidate.overhang_min_span,
            candidate.overhang_evidence_threshold,
            candidate.overhang_hit_increment,
            candidate.overhang_decay_per_cloud,
            candidate.overhang_evidence_max,
            candidate.gradient_discontinuity,
            candidate.slope_window_radius_cells,
            candidate.min_points_per_cell,
        )
        if any(value <= 0 for value in positive):
            return SetParametersResult(
                successful=False, reason='terrain limits must be positive'
            )
        if (
            not math.isfinite(candidate.slope_height_noise_tolerance)
            or candidate.slope_height_noise_tolerance < 0.0
        ):
            return SetParametersResult(
                successful=False,
                reason='slope_height_noise_tolerance must be non-negative',
            )
        if (
            candidate.overhang_evidence_threshold
            > candidate.overhang_evidence_max
            or candidate.overhang_hit_increment
            > candidate.overhang_evidence_max
            or candidate.overhang_evidence_max > 255
        ):
            return SetParametersResult(
                successful=False,
                reason=(
                    'overhang evidence threshold and hit must not exceed max; '
                    'max must not exceed 255'
                ),
            )
        self.limits = candidate
        self.grid.limits = candidate
        self.grid.recompute_layers()
        self.get_logger().info('Applied terrain limit parameters')
        return SetParametersResult(successful=True)

    def _sensor_offset(self):
        return np.array([
            float(self.get_parameter('sensor_offset_x').value),
            float(self.get_parameter('sensor_offset_y').value),
            float(self.get_parameter('sensor_offset_z').value),
        ], dtype=np.float32)

    def _odometry_callback(self, message):
        position = message.pose.pose.position
        orientation = message.pose.pose.orientation
        try:
            rotation = quaternion_rotation_matrix(np.array([
                orientation.x,
                orientation.y,
                orientation.z,
                orientation.w,
            ]))
        except ValueError as error:
            self.get_logger().warning(
                'Ignoring odometry with invalid orientation: %s' % error
            )
            return
        robot_position = np.array(
            [position.x, position.y, position.z], dtype=np.float32
        )
        stamp_ns = stamp_nanoseconds(message.header.stamp)
        with self.pose_lock:
            self.robot_position = robot_position
            self.body_to_map_rotation = rotation
            self.sensor_position = (
                robot_position + rotation @ self._sensor_offset()
            )
            self.pose_received = True
            if (
                self.pose_history
                and stamp_ns > 0
                and stamp_ns < self.pose_history[-1][0]
            ):
                self.pose_history.clear()
            self.pose_history.append((stamp_ns, robot_position, rotation))

    def _cloud_callback(self, message):
        with self.pose_lock:
            pose_received = self.pose_received
            pose_history = tuple(self.pose_history)
        if not pose_received:
            if not self.warned_waiting_for_odometry:
                self.get_logger().warning(
                    'Waiting for 6DoF odometry before fusing terrain clouds'
                )
                self.warned_waiting_for_odometry = True
            return
        cloud_stamp_ns = stamp_nanoseconds(message.header.stamp)
        tolerance_s = float(
            self.get_parameter('pose_sync_tolerance_s').value
        )
        pose_sample = pose_sample_for_stamp(
            pose_history,
            cloud_stamp_ns,
            int(tolerance_s * 1_000_000_000),
        )
        if pose_sample is None:
            now_ns = self.get_clock().now().nanoseconds
            if now_ns - self.last_pose_sync_warning_ns >= 5_000_000_000:
                self.get_logger().warning(
                    'Ignoring terrain cloud without synchronized 6DoF pose '
                    '(tolerance %.3f s)' % tolerance_s
                )
                self.last_pose_sync_warning_ns = now_ns
            return
        robot_position, body_to_map_rotation = pose_sample
        sensor_position = (
            robot_position + body_to_map_rotation @ self._sensor_offset()
        )
        points = cloud_to_xyz(message)
        stamp = message.header.stamp
        header = Header(stamp=stamp, frame_id=self.map_frame)
        self.raw_pub.publish(make_xyzi_cloud(header, points))
        filtered = geometry_filter(
            points,
            sensor_position,
            float(self.get_parameter('min_range').value),
            float(self.get_parameter('max_range').value),
            float(self.get_parameter('min_relative_z').value),
            float(self.get_parameter('max_relative_z').value),
            float(self.get_parameter('self_filter_radius').value),
            self_filter_position=robot_position,
            body_to_map_rotation=body_to_map_rotation,
        )
        self.filtered_pub.publish(make_xyzi_cloud(header, filtered))
        sampled = voxel_downsample(
            filtered,
            float(self.get_parameter('voxel_leaf_size').value),
        )
        self.voxel_pub.publish(make_xyzi_cloud(header, sampled))
        denoised = adaptive_radius_outlier_filter(
            sampled,
            sensor_position,
            int(self.get_parameter('outlier_min_neighbors').value),
            float(self.get_parameter('outlier_base_radius').value),
            float(self.get_parameter('outlier_range_ratio').value),
        )
        denoised_message = make_xyzi_cloud(header, denoised)
        self.denoised_pub.publish(denoised_message)
        self.downsampled_pub.publish(denoised_message)
        touched = 0
        if denoised.size:
            touched = self.grid.update(denoised, recompute=False)
        # The body/self-filter region is intentionally unobserved. Fill only
        # the currently occupied footprint so it cannot become a false cliff.
        footprint_length = float(
            self.get_parameter('footprint_length').value
        )
        footprint_width = float(
            self.get_parameter('footprint_width').value
        )
        yaw = math.atan2(
            float(body_to_map_rotation[1, 0]),
            float(body_to_map_rotation[0, 0]),
        )
        repaired = self.grid.fill_robot_footprint_box(
            float(robot_position[0]),
            float(robot_position[1]),
            yaw,
            footprint_length / 2.0,
            footprint_width / 2.0,
            sample_radius=float(
                self.get_parameter('footprint_fill_sample_radius').value
            ),
            cell_intersection_margin=self.grid.resolution / math.sqrt(2.0),
            recompute=False,
        )
        interpolated = self.grid.interpolate_small_gaps(
            float(self.get_parameter('terrain_interpolation_radius').value),
            recompute=False,
        )
        if touched or repaired or interpolated:
            self.grid.recompute_layers()
        self.grid.allow_robot_footprint_slope_escape_box(
            float(robot_position[0]),
            float(robot_position[1]),
            yaw,
            footprint_length / 2.0,
            footprint_width / 2.0,
            float(
                self.get_parameter(
                    'footprint_escape_slope_margin_deg'
                ).value
            ),
            cell_intersection_margin=self.grid.resolution / math.sqrt(2.0),
        )
        self.cloud_count += 1
        publish_every = max(
            1, int(self.get_parameter('publish_every_n_clouds').value)
        )
        if self.cloud_count % publish_every == 0:
            self._publish_map(header)

    def _publish_map(self, header):
        x, y = self.grid.cell_centers()
        known = self.grid.known & np.isfinite(self.grid.elevation)
        red_boundary = self.red_boundary.copy()
        fused_cost = self.grid.cost.copy()
        fused_cost[red_boundary] = LETHAL_COST
        xyz = np.column_stack((
            x[known], y[known], self.grid.elevation[known]
        ))
        self.layer_publishers['elevation'].publish(
            make_xyzi_cloud(header, xyz, self.grid.elevation[known])
        )
        for name in ('slope', 'roughness', 'step'):
            values = getattr(self.grid, name)
            valid = known & np.isfinite(values)
            layer_xyz = np.column_stack((
                x[valid], y[valid], self.grid.elevation[valid]
            ))
            self.layer_publishers[name].publish(
                make_xyzi_cloud(header, layer_xyz, values[valid])
            )
        for name in ('overhang', 'cliff', 'red_boundary'):
            mask = (
                red_boundary if name == 'red_boundary'
                else getattr(self.grid, name)
            )
            valid = mask & np.isfinite(self.grid.elevation)
            layer_xyz = np.column_stack((
                x[valid], y[valid], self.grid.elevation[valid] + 0.05
            ))
            self.layer_publishers[name].publish(
                make_xyzi_cloud(
                    header, layer_xyz,
                    np.full(np.count_nonzero(valid), 100.0),
                )
            )
            self.mask_publishers[name].publish(
                self._occupancy_grid(
                    header, np.where(mask, 100, np.where(known, 0, -1))
                )
            )
        obstacle = (fused_cost == LETHAL_COST) & known
        obstacle_xyz = np.column_stack((
            x[obstacle], y[obstacle], self.grid.elevation[obstacle] + 0.08
        ))
        self.obstacle_pub.publish(
            make_xyzi_cloud(
                header, obstacle_xyz,
                np.full(np.count_nonzero(obstacle), 100.0),
            )
        )
        self.costmap_pub.publish(self._occupancy_grid(header, fused_cost))
        grid_map_every = max(
            1,
            int(
                self.get_parameter(
                    'publish_grid_map_every_n_clouds'
                ).value
            ),
        )
        if (
            self.grid_map_pub is not None
            and self.cloud_count % grid_map_every == 0
        ):
            self.grid_map_pub.publish(self._grid_map_message(header))

    def _grid_map_message(self, header):
        """Serialize terrain layers as an ANYbotics/ETH GridMap message."""
        message = GridMap()
        message.header = header
        message.info = GridMapInfo()
        message.info.resolution = self.grid.resolution
        message.info.length_x = self.grid.width * self.grid.resolution
        message.info.length_y = self.grid.height * self.grid.resolution
        message.info.pose.position.x = (
            self.grid.origin_x + message.info.length_x / 2.0
        )
        message.info.pose.position.y = (
            self.grid.origin_y + message.info.length_y / 2.0
        )
        message.info.pose.orientation.w = 1.0
        layer_names = (
            'elevation',
            'slope',
            'roughness',
            'step',
            'overhang',
            'cliff',
            'red_boundary',
            'traversability',
        )
        message.layers = list(layer_names)
        message.basic_layers = ['elevation']
        message.outer_start_index = 0
        message.inner_start_index = 0
        known = self.grid.known
        for name in layer_names:
            values = np.full(
                (self.grid.height, self.grid.width),
                np.nan,
                dtype=np.float32,
            )
            if name == 'traversability':
                valid = known & (self.grid.cost >= 0)
                values[valid] = (
                    self.grid.cost[valid].astype(np.float32) / 100.0
                )
                values[self.red_boundary] = 1.0
            elif name == 'red_boundary':
                values[known] = 0.0
                values[self.red_boundary] = 1.0
            elif name in ('overhang', 'cliff'):
                valid = known
                values[valid] = getattr(
                    self.grid, name
                )[valid].astype(np.float32)
            else:
                source = getattr(self.grid, name)
                valid = known & np.isfinite(source)
                values[valid] = source[valid]
            # GridMap matrices use [x, y] indices and index (0, 0) is at the
            # positive-x/positive-y corner. ElevationGrid uses [y, x] with a
            # negative-x/negative-y origin, so transpose and reverse both axes.
            grid_map_values = np.flip(values, axis=(0, 1)).T
            array = Float32MultiArray()
            array.layout.dim = [
                MultiArrayDimension(
                    label='column_index',
                    size=grid_map_values.shape[1],
                    stride=grid_map_values.size,
                ),
                MultiArrayDimension(
                    label='row_index',
                    size=grid_map_values.shape[0],
                    stride=grid_map_values.shape[0],
                ),
            ]
            array.layout.data_offset = 0
            array.data = grid_map_values.ravel(order='F').tolist()
            message.data.append(array)
        return message

    def _occupancy_grid(self, header, values):
        message = OccupancyGrid()
        message.header = header
        message.info.map_load_time = header.stamp
        message.info.resolution = self.grid.resolution
        message.info.width = self.grid.width
        message.info.height = self.grid.height
        message.info.origin = Pose()
        message.info.origin.position.x = self.grid.origin_x
        message.info.origin.position.y = self.grid.origin_y
        message.info.origin.orientation.w = 1.0
        message.data = np.asarray(values, dtype=np.int8).ravel().tolist()
        return message


def main(args=None):
    rclpy.init(args=args)
    node = TerrainMapper()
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
