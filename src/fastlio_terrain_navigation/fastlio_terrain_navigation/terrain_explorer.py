"""Autonomously explore reachable unknown terrain through safe frontiers."""

import math
import time
from typing import List, Optional, Sequence, Tuple

import numpy as np
import rclpy
from scipy import ndimage
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, Quaternion
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, ColorRGBA, String
from std_srvs.srv import SetBool
from visualization_msgs.msg import Marker, MarkerArray


Candidate = Tuple[float, float, int, int]
Exclusion = Tuple[float, float, float]
TimedPoint = Tuple[float, float, float]


def _map_cell(
    grid: OccupancyGrid, x: float, y: float
) -> Optional[Tuple[int, int]]:
    resolution = float(grid.info.resolution)
    if resolution <= 0.0:
        return None
    orientation = grid.info.origin.orientation
    yaw = math.atan2(
        2.0 * orientation.w * orientation.z,
        1.0 - 2.0 * orientation.z * orientation.z,
    )
    delta_x = x - grid.info.origin.position.x
    delta_y = y - grid.info.origin.position.y
    local_x = math.cos(yaw) * delta_x + math.sin(yaw) * delta_y
    local_y = -math.sin(yaw) * delta_x + math.cos(yaw) * delta_y

    def boundary_safe_floor(value: float) -> int:
        scaled = value / resolution
        nearest = round(scaled)
        if math.isclose(scaled, nearest, rel_tol=0.0, abs_tol=1e-4):
            scaled = float(nearest)
        return math.floor(scaled)

    row = boundary_safe_floor(local_y)
    column = boundary_safe_floor(local_x)
    if not (
        0 <= row < int(grid.info.height)
        and 0 <= column < int(grid.info.width)
    ):
        return None
    return row, column


def _map_point(
    grid: OccupancyGrid, row: int, column: int
) -> Tuple[float, float]:
    resolution = float(grid.info.resolution)
    local_x = (column + 0.5) * resolution
    local_y = (row + 0.5) * resolution
    orientation = grid.info.origin.orientation
    yaw = math.atan2(
        2.0 * orientation.w * orientation.z,
        1.0 - 2.0 * orientation.z * orientation.z,
    )
    return (
        grid.info.origin.position.x
        + math.cos(yaw) * local_x
        - math.sin(yaw) * local_y,
        grid.info.origin.position.y
        + math.sin(yaw) * local_x
        + math.cos(yaw) * local_y,
    )


def known_cell_count(grid: Optional[OccupancyGrid]) -> int:
    """Count observed terrain cells, including known obstacles."""
    if grid is None:
        return 0
    return int(np.count_nonzero(np.asarray(grid.data) >= 0))


def _distance_field(
    source: np.ndarray, max_distance: Optional[int] = None
) -> np.ndarray:
    """Return an eight-connected distance field in grid cells."""
    source = np.asarray(source, dtype=bool)
    distance = np.full(source.shape, -1, dtype=np.int32)
    if source.ndim != 2 or not np.any(source):
        return distance
    distance = ndimage.distance_transform_cdt(
        ~source, metric='chessboard'
    ).astype(np.int32, copy=False)
    if max_distance is not None:
        distance[distance > max_distance] = -1
    return distance


def _reachable_distance(
    free: np.ndarray, start: Optional[Tuple[int, int]]
) -> np.ndarray:
    """Return a distance lower bound only in the robot's free component."""
    height, width = free.shape
    distance = np.full((height, width), -1, dtype=np.int32)
    if not np.any(free) or start is None:
        return distance
    start_row, start_column = start
    if not free[start_row, start_column]:
        return distance
    seed = np.zeros_like(free, dtype=bool)
    seed[start_row, start_column] = True
    # Four-connected propagation has the same components as the former
    # eight-connected flood fill with diagonal corner cutting forbidden.
    reachable = ndimage.binary_propagation(
        seed,
        structure=np.asarray(
            ((0, 1, 0), (1, 1, 1), (0, 1, 0)), dtype=bool
        ),
        mask=free,
    )
    # The direct chessboard distance is a lower bound used only for ranking.
    # Nav2 computes and collision-checks the actual route to the chosen goal.
    distance = ndimage.distance_transform_cdt(
        ~seed, metric='chessboard'
    ).astype(np.int32, copy=False)
    distance[~reachable] = -1
    return distance


def _window_sum(
    integral: np.ndarray,
    row: int,
    column: int,
    radius: int,
) -> int:
    height = integral.shape[0] - 1
    width = integral.shape[1] - 1
    row_min = max(0, row - radius)
    row_max = min(height, row + radius + 1)
    column_min = max(0, column - radius)
    column_max = min(width, column + radius + 1)
    return int(
        integral[row_max, column_max]
        - integral[row_min, column_max]
        - integral[row_max, column_min]
        + integral[row_min, column_min]
    )


def safe_frontier_candidates(
    grid: OccupancyGrid,
    robot_x: float,
    robot_y: float,
    clearance_m: float,
    max_cost: int = 70,
    obstacle_clearance_m: float = 0.45,
    information_radius_m: float = 2.0,
    distance_penalty: float = 0.35,
    min_goal_distance_m: float = 0.0,
    excluded_points: Sequence[Exclusion] = (),
    robot_yaw: Optional[float] = None,
    heading_penalty: float = 0.0,
    path_clearance_m: float = 0.0,
    centerline_weight: float = 0.0,
    centerline_clearance_m: float = 0.0,
    backtrack_penalty: float = 0.0,
    backtrack_angle_rad: float = 2.094,
    maximum_frontier_heading_error_rad: float = math.pi,
) -> List[Candidate]:
    """Rank safe staging cells on reachable known/unknown boundaries.

    The returned tuple is ``(score, -path_distance, row, column)``. Unknown
    cells are never returned or traversed, and disconnected free islands are
    excluded before Nav2 is asked to plan.
    """
    width = int(grid.info.width)
    height = int(grid.info.height)
    resolution = float(grid.info.resolution)
    if (
        width <= 0
        or height <= 0
        or resolution <= 0.0
        or len(grid.data) != width * height
    ):
        return []
    costs = np.asarray(grid.data, dtype=np.int16).reshape(height, width)
    free = (costs >= 0) & (costs < max_cost)
    unknown = costs < 0
    if not np.any(free) or not np.any(unknown):
        return []

    frontier_clearance = max(1, int(math.ceil(clearance_m / resolution)))
    obstacle_clearance = max(
        0, int(math.ceil(obstacle_clearance_m / resolution))
    )
    path_clearance = max(
        0, int(math.ceil(path_clearance_m / resolution))
    )
    # A frontier goal is part of the traversable path, so it must survive the
    # same unknown-space erosion as every intermediate path cell.  Metric
    # values that differ slightly can round up to the same grid-cell radius
    # (for example 0.60 m and 0.55 m at 0.10 m/cell).  Select the next safe
    # ring in that case instead of making the candidate predicates mutually
    # exclusive.
    candidate_clearance = max(
        frontier_clearance,
        path_clearance + 1 if path_clearance > 0 else frontier_clearance,
    )
    unknown_distance = _distance_field(
        unknown, candidate_clearance
    )
    occupied_distance = _distance_field(
        costs >= max_cost, max(obstacle_clearance, path_clearance)
    )
    centerline_distance = None
    if centerline_weight > 0.0 and centerline_clearance_m > 0.0:
        occupied = costs >= max_cost
        if np.any(occupied):
            centerline_distance = ndimage.distance_transform_edt(~occupied)
    safe_free = free.copy()
    if path_clearance > 0:
        safe_free &= (
            (unknown_distance < 0)
            | (unknown_distance > path_clearance)
        )
        safe_free &= (
            (occupied_distance < 0)
            | (occupied_distance > path_clearance)
        )
    robot_cell = _map_cell(grid, robot_x, robot_y)
    reachable_free = safe_free.copy()
    if (
        robot_cell is not None
        and free[robot_cell]
        and not safe_free[robot_cell]
        and path_clearance > 0
    ):
        # Nav2 may accept a goal up to its xy tolerance closer to a boundary.
        # Open only a robot-centered patch of measured free space so the next
        # plan can retreat into the fully eroded component. This cannot bridge
        # a remote narrow passage or turn unknown cells into traversable ones.
        start_row, start_column = robot_cell
        row_min = max(0, start_row - path_clearance)
        row_max = min(height, start_row + path_clearance + 1)
        column_min = max(0, start_column - path_clearance)
        column_max = min(width, start_column + path_clearance + 1)
        rows, columns = np.ogrid[
            row_min:row_max, column_min:column_max
        ]
        local_disc = (
            (rows - start_row) ** 2 + (columns - start_column) ** 2
            <= path_clearance * path_clearance
        )
        reachable_free[
            row_min:row_max, column_min:column_max
        ] |= (
            free[row_min:row_max, column_min:column_max]
            & local_disc
        )
    reachable = _reachable_distance(reachable_free, robot_cell)
    if not np.any(reachable >= 0):
        return []
    candidate_mask = (
        safe_free
        & (reachable >= 0)
        & (unknown_distance == candidate_clearance)
    )
    if obstacle_clearance > 0:
        candidate_mask &= (
            (occupied_distance < 0)
            | (occupied_distance > obstacle_clearance)
        )

    unknown_values = unknown.astype(np.int32)
    integral = np.pad(unknown_values, ((1, 0), (1, 0)))
    integral = integral.cumsum(axis=0).cumsum(axis=1)
    information_radius = max(
        candidate_clearance + 1,
        int(math.ceil(information_radius_m / resolution)),
    )
    candidates: List[Candidate] = []
    for row, column in zip(*np.nonzero(candidate_mask)):
        row = int(row)
        column = int(column)
        x, y = _map_point(grid, row, column)
        direct_distance = math.hypot(x - robot_x, y - robot_y)
        if direct_distance < min_goal_distance_m:
            continue
        if any(
            math.hypot(x - excluded_x, y - excluded_y) < radius
            for excluded_x, excluded_y, radius in excluded_points
        ):
            continue
        path_distance = float(reachable[row, column]) * resolution
        information_cells = _window_sum(
            integral, row, column, information_radius
        )
        information_area = information_cells * resolution * resolution
        score = information_area - distance_penalty * path_distance
        if robot_yaw is not None:
            target_yaw = math.atan2(y - robot_y, x - robot_x)
            heading_error = math.atan2(
                math.sin(target_yaw - robot_yaw),
                math.cos(target_yaw - robot_yaw),
            )
            maximum_heading_error = float(np.clip(
                maximum_frontier_heading_error_rad, 0.0, math.pi
            ))
            if abs(heading_error) > maximum_heading_error:
                continue
            score -= max(0.0, heading_penalty) * abs(heading_error)
            if abs(heading_error) > backtrack_angle_rad:
                score -= max(0.0, backtrack_penalty)
        if centerline_distance is not None:
            clearance = min(
                centerline_clearance_m,
                float(centerline_distance[row, column]) * resolution,
            )
            score += centerline_weight * clearance
        candidates.append((score, -path_distance, row, column))
    candidates.sort(reverse=True)
    return candidates


def exclude_frontier_candidates(
    grid: OccupancyGrid,
    candidates: Sequence[Candidate],
    excluded_points: Sequence[Exclusion],
) -> List[Candidate]:
    """Apply goal-history exclusions without rebuilding distance fields."""
    if not excluded_points:
        return list(candidates)
    accepted = []
    for candidate in candidates:
        _score, _distance, row, column = candidate
        x, y = _map_point(grid, row, column)
        if any(
            math.hypot(x - excluded_x, y - excluded_y) < radius
            for excluded_x, excluded_y, radius in excluded_points
        ):
            continue
        accepted.append(candidate)
    return accepted


def point_is_traversable(
    grid: OccupancyGrid,
    x: float,
    y: float,
    max_cost: int,
    obstacle_clearance_m: float,
) -> bool:
    """Recheck an active goal against newly observed terrain obstacles."""
    cell = _map_cell(grid, x, y)
    if cell is None:
        return False
    height = int(grid.info.height)
    width = int(grid.info.width)
    costs = np.asarray(grid.data, dtype=np.int16).reshape(height, width)
    row, column = cell
    if not (0 <= costs[row, column] < max_cost):
        return False
    radius = int(
        math.ceil(obstacle_clearance_m / float(grid.info.resolution))
    )
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            if dx * dx + dy * dy > radius * radius:
                continue
            next_row = row + dy
            next_column = column + dx
            if not (0 <= next_row < height and 0 <= next_column < width):
                continue
            if costs[next_row, next_column] >= max_cost:
                return False
    return True


def safe_continuation_goal(
    grid: OccupancyGrid,
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    maximum_distance_m: float,
    minimum_distance_m: float,
    maximum_angle_rad: float,
    angle_step_rad: float,
    max_cost: int,
    clearance_m: float,
    excluded_points: Sequence[Exclusion] = (),
) -> Optional[Tuple[float, float]]:
    """Find a short, fully observed forward segment for active exploration.

    This is a bounded fallback for camera-guided courses where conservative
    frontier erosion can temporarily remove every staging cell.  It never
    targets an unknown cell; the visual corridor and lidar safety gate remain
    responsible for correcting or stopping the resulting Nav2 command.
    """
    resolution = float(grid.info.resolution)
    maximum_distance = max(0.0, float(maximum_distance_m))
    minimum_distance = max(resolution, float(minimum_distance_m))
    if resolution <= 0.0 or maximum_distance < minimum_distance:
        return None
    maximum_angle = max(0.0, min(math.pi / 2.0, maximum_angle_rad))
    angle_step = max(math.radians(1.0), float(angle_step_rad))
    angle_offsets = [0.0]
    offset = angle_step
    while offset <= maximum_angle + 1e-6:
        angle_offsets.extend((offset, -offset))
        offset += angle_step
    distance_step = max(resolution, 0.10)
    distances = np.arange(
        maximum_distance,
        minimum_distance - 0.5 * distance_step,
        -distance_step,
    )
    sample_step = max(0.05, 0.5 * resolution)
    for distance in distances:
        for angle_offset in angle_offsets:
            heading = robot_yaw + angle_offset
            target_x = robot_x + float(distance) * math.cos(heading)
            target_y = robot_y + float(distance) * math.sin(heading)
            if any(
                math.hypot(target_x - x, target_y - y) < radius
                for x, y, radius in excluded_points
            ):
                continue
            sample_count = max(1, int(math.ceil(distance / sample_step)))
            if all(
                point_is_traversable(
                    grid,
                    robot_x + distance * index / sample_count
                    * math.cos(heading),
                    robot_y + distance * index / sample_count
                    * math.sin(heading),
                    max_cost,
                    clearance_m,
                )
                for index in range(1, sample_count + 1)
            ):
                return target_x, target_y
    return None


class TerrainExplorer(Node):
    def __init__(self):
        super().__init__('terrain_explorer')
        self.declare_parameter('costmap_topic', '/terrain_map/costmap')
        self.declare_parameter('odometry_topic', '/terrain/odometry_3d')
        self.declare_parameter('action_name', '/navigate_to_pose')
        self.declare_parameter('spin_action_name', '/spin')
        self.declare_parameter('frontier_clearance_m', 1.20)
        self.declare_parameter('obstacle_clearance_m', 0.55)
        self.declare_parameter('path_clearance_m', 0.35)
        self.declare_parameter('information_radius_m', 2.0)
        self.declare_parameter('distance_penalty', 0.35)
        self.declare_parameter('heading_penalty', 4.0)
        self.declare_parameter('backtrack_penalty', 8.0)
        self.declare_parameter('backtrack_angle_rad', 2.094)
        self.declare_parameter(
            'maximum_frontier_heading_error_rad', math.pi
        )
        self.declare_parameter('centerline_weight', 4.0)
        self.declare_parameter('centerline_clearance_m', 1.20)
        self.declare_parameter('min_goal_distance_m', 1.20)
        self.declare_parameter('goal_replan_period_s', 2.0)
        self.declare_parameter('goal_timeout_s', 120.0)
        self.declare_parameter('goal_unsafe_confirmations', 5)
        self.declare_parameter('action_response_timeout_s', 15.0)
        self.declare_parameter('visited_goal_radius_m', 1.50)
        self.declare_parameter('route_exclusion_radius_m', 1.10)
        self.declare_parameter('route_sample_spacing_m', 0.50)
        self.declare_parameter('max_route_history_points', 2000)
        self.declare_parameter('failed_goal_radius_m', 1.75)
        self.declare_parameter('stagnant_goal_radius_m', 2.50)
        self.declare_parameter('failed_goal_cooldown_s', 45.0)
        self.declare_parameter('min_map_gain_cells', 25)
        self.declare_parameter('minimum_known_cells', 100)
        self.declare_parameter('minimum_completion_route_length_m', 0.0)
        self.declare_parameter('continuation_goal_enabled', False)
        self.declare_parameter('continuation_goal_distance_m', 1.40)
        self.declare_parameter('continuation_goal_min_distance_m', 0.60)
        self.declare_parameter(
            'continuation_goal_max_angle_rad', math.radians(45.0)
        )
        self.declare_parameter(
            'continuation_goal_angle_step_rad', math.radians(15.0)
        )
        self.declare_parameter('continuation_goal_clearance_m', 0.35)
        self.declare_parameter('completion_confirmations', 8)
        self.declare_parameter('completion_map_stability_cells', 25)
        self.declare_parameter('max_cost', 70)
        self.declare_parameter('bootstrap_scan_enabled', True)
        self.declare_parameter('bootstrap_scan_yaw_step_rad', math.pi / 2.0)
        self.declare_parameter('bootstrap_scan_max_turns', 4)
        self.declare_parameter('bootstrap_scan_max_known_cells', 5000)
        self.declare_parameter('bootstrap_scan_time_allowance_s', 25.0)
        self.declare_parameter('bootstrap_scan_timeout_s', 30.0)
        self.declare_parameter('completion_recheck_period_s', 10.0)
        self.declare_parameter('enabled', True)

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.grid: Optional[OccupancyGrid] = None
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.pose_received = False
        self.active_goal = None
        self.cancel_pending = False
        self.goal_request_future = None
        self.goal_request_started = 0.0
        self.goal_started = 0.0
        self.goal_unsafe_cycles = 0
        self.goal_target: Optional[Tuple[float, float]] = None
        self.goal_kind: Optional[str] = None
        self.goal_known_start = 0
        self.last_plan_time = 0.0
        self.visited_goals: List[Tuple[float, float]] = []
        self.covered_route: List[Tuple[float, float]] = []
        self.failed_goals: List[TimedPoint] = []
        self.no_candidate_cycles = 0
        self.no_candidate_known_cells: Optional[int] = None
        self.bootstrap_scan_attempts = 0
        self.frontier_goal_attempted = False
        self.exploration_complete = False
        self.completion_known_cells = 0
        self.last_status = ''
        self.enabled = bool(self.get_parameter('enabled').value)

        self.create_subscription(
            OccupancyGrid,
            str(self.get_parameter('costmap_topic').value),
            self._costmap_callback,
            map_qos,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter('odometry_topic').value),
            self._odometry_callback,
            10,
        )
        self.action_client = ActionClient(
            self,
            NavigateToPose,
            str(self.get_parameter('action_name').value),
        )
        self.spin_action_client = ActionClient(
            self,
            Spin,
            str(self.get_parameter('spin_action_name').value),
        )
        self.marker_pub = self.create_publisher(
            MarkerArray, '/terrain_explorer/frontiers', 1
        )
        self.status_pub = self.create_publisher(
            String, '/terrain_explorer/status', status_qos
        )
        self.complete_pub = self.create_publisher(
            Bool, '/terrain_explorer/complete', status_qos
        )
        self.enable_service = self.create_service(
            SetBool,
            '/terrain_explorer/set_enabled',
            self._set_enabled_callback,
        )
        self.create_timer(1.0, self._tick)
        self._set_complete(False)
        self._publish_status(
            'waiting_for_map' if self.enabled else 'disabled'
        )

    def _costmap_callback(self, message):
        self.grid = message

    def _odometry_callback(self, message):
        pose = message.pose.pose
        self.robot_x = pose.position.x
        self.robot_y = pose.position.y
        orientation = pose.orientation
        self.robot_yaw = math.atan2(
            2.0 * (
                orientation.w * orientation.z
                + orientation.x * orientation.y
            ),
            1.0 - 2.0 * (
                orientation.y * orientation.y
                + orientation.z * orientation.z
            ),
        )
        self.pose_received = True
        self._record_route_sample()

    def _record_route_sample(self):
        """Remember explored corridors so the next goal advances, not repeats."""
        if (
            self.active_goal is None
            or self.goal_kind not in ('frontier', 'continuation')
        ):
            return
        spacing = max(
            0.05,
            float(self.get_parameter('route_sample_spacing_m').value),
        )
        if self.covered_route:
            last_x, last_y = self.covered_route[-1]
            if math.hypot(
                self.robot_x - last_x, self.robot_y - last_y
            ) < spacing:
                return
        self.covered_route.append((self.robot_x, self.robot_y))
        maximum = max(
            1, int(self.get_parameter('max_route_history_points').value)
        )
        if len(self.covered_route) > maximum:
            del self.covered_route[:-maximum]

    def _publish_status(self, status: str):
        if status == self.last_status:
            return
        self.last_status = status
        self.status_pub.publish(String(data=status))
        self.get_logger().info(status)

    def _publish_status_heartbeat(self):
        if self.last_status:
            self.status_pub.publish(String(data=self.last_status))

    def _set_complete(self, complete: bool):
        self.exploration_complete = complete
        self.complete_pub.publish(Bool(data=complete))

    def _set_enabled_callback(self, request, response):
        requested = bool(request.data)
        if requested == self.enabled:
            response.success = True
            response.message = 'already_enabled' if requested else 'already_disabled'
            return response

        self.enabled = requested
        if requested:
            self.no_candidate_cycles = 0
            self.no_candidate_known_cells = None
            self.bootstrap_scan_attempts = 0
            self.frontier_goal_attempted = False
            self.goal_unsafe_cycles = 0
            self.visited_goals.clear()
            self.covered_route.clear()
            self.failed_goals.clear()
            self.last_plan_time = 0.0
            self._set_complete(False)
            self._publish_status(
                'enabled; waiting_for_map'
                if self.grid is None else 'enabled; planning'
            )
            response.message = 'enabled'
        else:
            if self.active_goal is not None and not self.cancel_pending:
                self._cancel_active_goal('disabled')
            else:
                self._publish_status('disabled')
            response.message = 'disabled'
        response.success = True
        return response

    def _visited_exclusions(self) -> List[Exclusion]:
        visited_radius = float(
            self.get_parameter('visited_goal_radius_m').value
        )
        return [
            (x, y, visited_radius) for x, y in self.visited_goals
        ]

    def _failed_exclusions(self, now: float) -> List[Exclusion]:
        failed_radius = float(
            self.get_parameter('failed_goal_radius_m').value
        )
        cooldown = float(
            self.get_parameter('failed_goal_cooldown_s').value
        )
        return [
            (x, y, failed_radius)
            for x, y, failed_at in self.failed_goals
            if now - failed_at < cooldown
        ]

    def _route_exclusions(self) -> List[Exclusion]:
        radius = float(
            self.get_parameter('route_exclusion_radius_m').value
        )
        return [(x, y, radius) for x, y in self.covered_route]

    def _covered_route_length(self) -> float:
        return sum(
            math.hypot(next_x - x, next_y - y)
            for (x, y), (next_x, next_y) in zip(
                self.covered_route, self.covered_route[1:]
            )
        )

    def _failure_retry_seconds(self, now: float) -> float:
        cooldown = float(
            self.get_parameter('failed_goal_cooldown_s').value
        )
        active = [
            failed_at + cooldown - now
            for _x, _y, failed_at in self.failed_goals
            if failed_at + cooldown > now
        ]
        return max(0.0, min(active)) if active else 0.0

    def _tick(self):
        # The web monitor treats this state as a heartbeat. Keep publishing
        # while a goal is active even when the status text does not change.
        self._publish_status_heartbeat()
        if not self.enabled:
            self._publish_status('disabled')
            return
        if self.grid is None:
            self._publish_status('waiting_for_map')
            return
        if not self.pose_received:
            self._publish_status('waiting_for_odometry')
            return

        now = time.monotonic()
        if self.goal_request_future is not None:
            timeout = float(
                self.get_parameter('action_response_timeout_s').value
            )
            if now - self.goal_request_started > timeout:
                stale_future = self.goal_request_future
                self.goal_request_future = None
                stale_future.cancel()
                self._record_failed_goal(False)
                self._publish_status('goal response timed out; replanning')
            return

        if self.active_goal is not None:
            self._monitor_active_goal(now)
            return
        period_name = (
            'completion_recheck_period_s'
            if self.exploration_complete else 'goal_replan_period_s'
        )
        period = float(self.get_parameter(period_name).value)
        if now - self.last_plan_time < period:
            return
        self.last_plan_time = now
        self._plan_next_goal(recheck_only=self.exploration_complete)

    def _monitor_active_goal(self, now: float):
        if self.cancel_pending or self.goal_target is None:
            return
        is_bootstrap_scan = self.goal_kind == 'bootstrap_scan'
        timeout_name = (
            'bootstrap_scan_timeout_s'
            if is_bootstrap_scan else 'goal_timeout_s'
        )
        timeout = float(self.get_parameter(timeout_name).value)
        if now - self.goal_started > timeout:
            self._cancel_active_goal(
                'bootstrap scan timed out'
                if is_bootstrap_scan else 'frontier goal timed out'
            )
            return
        # A bootstrap goal rotates at the robot's current position. The local
        # controller already collision-checks the complete footprint; applying
        # frontier staging clearance here made one fresh lidar cell cancel a
        # 90-degree scan after only a fraction of the requested turn.
        if is_bootstrap_scan:
            return
        traversable = point_is_traversable(
            self.grid,
            self.goal_target[0],
            self.goal_target[1],
            int(self.get_parameter('max_cost').value),
            float(self.get_parameter('obstacle_clearance_m').value),
        )
        if traversable:
            self.goal_unsafe_cycles = 0
            return
        self.goal_unsafe_cycles += 1
        confirmations = max(
            1,
            int(
                self.get_parameter('goal_unsafe_confirmations').value
            ),
        )
        if self.goal_unsafe_cycles >= confirmations:
            self._cancel_active_goal('frontier goal became unsafe')

    def _plan_next_goal(self, recheck_only: bool = False):
        all_candidates = safe_frontier_candidates(
            self.grid,
            self.robot_x,
            self.robot_y,
            float(self.get_parameter('frontier_clearance_m').value),
            int(self.get_parameter('max_cost').value),
            float(self.get_parameter('obstacle_clearance_m').value),
            float(self.get_parameter('information_radius_m').value),
            float(self.get_parameter('distance_penalty').value),
            float(self.get_parameter('min_goal_distance_m').value),
            (),
            self.robot_yaw,
            float(self.get_parameter('heading_penalty').value),
            float(self.get_parameter('path_clearance_m').value),
            float(self.get_parameter('centerline_weight').value),
            float(self.get_parameter('centerline_clearance_m').value),
            float(self.get_parameter('backtrack_penalty').value),
            float(self.get_parameter('backtrack_angle_rad').value),
            float(self.get_parameter(
                'maximum_frontier_heading_error_rad'
            ).value),
        )
        visited_candidates = exclude_frontier_candidates(
            self.grid, all_candidates, self._visited_exclusions()
        )
        fresh_candidates = exclude_frontier_candidates(
            self.grid, visited_candidates, self._route_exclusions()
        )
        now = time.monotonic()
        candidates = exclude_frontier_candidates(
            self.grid, fresh_candidates, self._failed_exclusions(now)
        )
        self._publish_markers(candidates)
        if not candidates:
            if recheck_only:
                return
            if not all_candidates:
                frontier_state = 'none'
            elif not visited_candidates:
                frontier_state = 'visited'
            elif not fresh_candidates:
                frontier_state = 'covered'
            else:
                frontier_state = 'failed'
            self._handle_no_candidates(frontier_state, now)
            return
        if self.exploration_complete:
            self._set_complete(False)
            self._publish_status('new reachable frontier detected; resuming')
        self.no_candidate_cycles = 0
        self.no_candidate_known_cells = None
        _score, _negative_distance, row, column = candidates[0]
        x, y = _map_point(self.grid, row, column)
        self._send_goal(x, y, candidates[0])

    def _handle_no_candidates(self, frontier_state: str, now: float):
        known = known_cell_count(self.grid)
        minimum_known = int(
            self.get_parameter('minimum_known_cells').value
        )
        if known < minimum_known:
            self._publish_status(
                'waiting for initial terrain observations (%d/%d)'
                % (known, minimum_known)
            )
            return
        has_unknown = any(value < 0 for value in self.grid.data)
        if has_unknown and self._try_bootstrap_scan():
            self.no_candidate_cycles = 0
            return
        minimum_route = max(
            0.0,
            float(self.get_parameter(
                'minimum_completion_route_length_m'
            ).value),
        )
        route_length = self._covered_route_length()
        course_route_complete = (
            minimum_route > 0.0 and route_length >= minimum_route
        )
        if (
            route_length < minimum_route
            and self._try_continuation_goal()
        ):
            self.no_candidate_cycles = 0
            self.no_candidate_known_cells = known
            return
        if frontier_state == 'failed' and not course_route_complete:
            self.no_candidate_cycles = 0
            self.no_candidate_known_cells = known
            retry_seconds = self._failure_retry_seconds(now)
            self._publish_status(
                'reachable frontier cooling down after failure (%.0f s)'
                % retry_seconds
            )
            return
        if route_length < minimum_route:
            self.no_candidate_cycles = 0
            self.no_candidate_known_cells = known
            self._publish_status(
                'waiting for additional reachable frontier '
                '(route %.1f/%.1f m)' % (route_length, minimum_route)
            )
            return
        stable_delta = max(
            1,
            int(
                self.get_parameter(
                    'completion_map_stability_cells'
                ).value
            ),
        )
        if self.no_candidate_known_cells is None:
            self.no_candidate_known_cells = known
            self.no_candidate_cycles = 0
            self._publish_status(
                'waiting for terrain map to stabilize before completion'
            )
            return
        map_delta = known - self.no_candidate_known_cells
        if abs(map_delta) >= stable_delta:
            self.no_candidate_known_cells = known
            self.no_candidate_cycles = 0
            self._publish_status(
                'terrain map still updating (%+d cells); replanning'
                % map_delta
            )
            return
        self.no_candidate_cycles += 1
        required = max(
            1, int(self.get_parameter('completion_confirmations').value)
        )
        if frontier_state in ('visited', 'covered'):
            status = 'no unvisited reachable frontier'
        elif frontier_state == 'failed':
            status = 'course complete; remaining frontier exhausted'
        elif has_unknown:
            status = 'no safe reachable frontier'
        else:
            status = 'no reachable frontier'
        self._publish_status('%s (%d/%d)' % (
            status, self.no_candidate_cycles, required
        ))
        if self.no_candidate_cycles >= required:
            self.completion_known_cells = known
            self._set_complete(True)
            self._publish_status(
                'exploration complete: %d terrain cells observed' % known
            )

    def _try_continuation_goal(self) -> bool:
        if not bool(
            self.get_parameter('continuation_goal_enabled').value
        ):
            return False
        goal = safe_continuation_goal(
            self.grid,
            self.robot_x,
            self.robot_y,
            self.robot_yaw,
            float(self.get_parameter('continuation_goal_distance_m').value),
            float(
                self.get_parameter(
                    'continuation_goal_min_distance_m'
                ).value
            ),
            float(
                self.get_parameter(
                    'continuation_goal_max_angle_rad'
                ).value
            ),
            float(
                self.get_parameter(
                    'continuation_goal_angle_step_rad'
                ).value
            ),
            int(self.get_parameter('max_cost').value),
            float(
                self.get_parameter('continuation_goal_clearance_m').value
            ),
            self._failed_exclusions(time.monotonic()),
        )
        if goal is None:
            return False
        self._send_goal(
            goal[0], goal[1], None, goal_kind='continuation'
        )
        return True

    def _try_bootstrap_scan(self) -> bool:
        if not bool(
            self.get_parameter('bootstrap_scan_enabled').value
        ):
            return False
        if self.frontier_goal_attempted:
            return False
        maximum = max(
            0,
            int(self.get_parameter('bootstrap_scan_max_turns').value),
        )
        if self.bootstrap_scan_attempts >= maximum:
            return False
        maximum_known = max(
            0,
            int(
                self.get_parameter(
                    'bootstrap_scan_max_known_cells'
                ).value
            ),
        )
        if known_cell_count(self.grid) >= maximum_known:
            return False
        if not point_is_traversable(
            self.grid,
            self.robot_x,
            self.robot_y,
            int(self.get_parameter('max_cost').value),
            0.0,
        ):
            self._publish_status(
                'bootstrap scan blocked: robot cell is not traversable'
            )
            return False
        if not self.spin_action_client.server_is_ready():
            self._publish_status('waiting_for_nav2_spin_action_server')
            return True
        step = float(
            self.get_parameter('bootstrap_scan_yaw_step_rad').value
        )
        self.bootstrap_scan_attempts += 1
        self._send_spin_goal(step)
        return True

    def _send_spin_goal(self, angle: float):
        goal = Spin.Goal()
        goal.target_yaw = float(angle)
        allowance = max(
            1.0,
            float(
                self.get_parameter(
                    'bootstrap_scan_time_allowance_s'
                ).value
            ),
        )
        goal.time_allowance.sec = int(allowance)
        goal.time_allowance.nanosec = int(
            round((allowance - int(allowance)) * 1_000_000_000)
        )
        if goal.time_allowance.nanosec >= 1_000_000_000:
            goal.time_allowance.sec += 1
            goal.time_allowance.nanosec = 0

        self.goal_target = (self.robot_x, self.robot_y)
        self.goal_kind = 'bootstrap_scan'
        self.goal_unsafe_cycles = 0
        self.goal_known_start = known_cell_count(self.grid)
        self.goal_request_started = time.monotonic()
        self.goal_request_future = self.spin_action_client.send_goal_async(
            goal, feedback_callback=self._feedback_callback
        )
        self.goal_request_future.add_done_callback(
            self._goal_response_callback
        )
        maximum = int(
            self.get_parameter('bootstrap_scan_max_turns').value
        )
        self._publish_status(
            'bootstrap scan turn %d/%d by %.2f rad'
            % (self.bootstrap_scan_attempts, maximum, angle)
        )

    def _send_goal(
        self,
        x: float,
        y: float,
        candidate: Optional[Candidate],
        yaw_override: Optional[float] = None,
        goal_kind: str = 'frontier',
    ):
        if not self.action_client.server_is_ready():
            self._publish_status('waiting_for_nav2_action_server')
            return
        if goal_kind in ('frontier', 'continuation'):
            self.frontier_goal_attempted = True
        yaw = (
            math.atan2(y - self.robot_y, x - self.robot_x)
            if yaw_override is None else yaw_override
        )
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.grid.header.frame_id or 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation = Quaternion(
            z=math.sin(yaw * 0.5), w=math.cos(yaw * 0.5)
        )
        self.goal_target = (x, y)
        self.goal_kind = goal_kind
        self.goal_unsafe_cycles = 0
        self.goal_known_start = known_cell_count(self.grid)
        self.goal_request_started = time.monotonic()
        self.goal_request_future = self.action_client.send_goal_async(
            goal, feedback_callback=self._feedback_callback
        )
        self.goal_request_future.add_done_callback(
            self._goal_response_callback
        )
        if goal_kind == 'bootstrap_scan':
            maximum = int(
                self.get_parameter('bootstrap_scan_max_turns').value
            )
            self._publish_status(
                'bootstrap scan turn %d/%d toward yaw %.2f rad'
                % (self.bootstrap_scan_attempts, maximum, yaw)
            )
        elif goal_kind == 'continuation':
            self._publish_status(
                'sending safe continuation goal x=%.2f y=%.2f'
                % (x, y)
            )
        else:
            self._publish_status(
                'sending frontier goal x=%.2f y=%.2f '
                'score=%.2f path=%.2f m'
                % (x, y, candidate[0], -candidate[1])
            )

    def _cancel_active_goal(self, reason: str):
        self.cancel_pending = True
        self._publish_status(reason + '; canceling')
        future = self.active_goal.cancel_goal_async()
        future.add_done_callback(self._cancel_response_callback)

    def _cancel_response_callback(self, future):
        try:
            response = future.result()
        except Exception as error:
            self.get_logger().warning(
                'goal cancellation failed: %s' % error
            )
            self.cancel_pending = False
            return
        if not response.goals_canceling:
            self.get_logger().warning('Nav2 did not accept cancellation')
            self.cancel_pending = False

    def _goal_response_callback(self, future):
        if future is not self.goal_request_future:
            return
        self.goal_request_future = None
        try:
            goal_handle = future.result()
        except Exception as error:
            self.get_logger().warning(
                'frontier goal request failed: %s' % error
            )
            self._record_failed_goal(False)
            return
        if not goal_handle.accepted:
            if self.enabled:
                self._publish_status(
                    'bootstrap scan rejected'
                    if self.goal_kind == 'bootstrap_scan'
                    else 'frontier goal rejected'
                )
                self._record_failed_goal(False)
            else:
                self.goal_target = None
                self._publish_status('disabled')
            return
        self.active_goal = goal_handle
        self.cancel_pending = False
        self.goal_started = time.monotonic()
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._goal_result_callback)
        if not self.enabled:
            self._cancel_active_goal('disabled')
            return
        if self.goal_kind == 'bootstrap_scan':
            status = 'scanning_in_place'
        elif self.goal_kind == 'continuation':
            status = 'navigating_safe_continuation'
        else:
            status = 'navigating_to_frontier'
        self._publish_status(status)

    def _goal_result_callback(self, future):
        try:
            status = future.result().status
        except Exception as error:
            self.get_logger().warning(
                'frontier result unavailable: %s' % error
            )
            status = GoalStatus.STATUS_UNKNOWN
        known_after = known_cell_count(self.grid)
        gain = max(0, known_after - self.goal_known_start)
        minimum_gain = int(
            self.get_parameter('min_map_gain_cells').value
        )
        succeeded = status == GoalStatus.STATUS_SUCCEEDED
        if not self.enabled:
            self._publish_status('disabled')
        elif self.goal_kind == 'bootstrap_scan':
            self._publish_status(
                'bootstrap scan finished: status=%d map_gain=%d'
                % (status, gain)
            )
        elif self.goal_kind == 'continuation' and succeeded:
            self._publish_status(
                'safe continuation reached; discovered %d terrain cells'
                % gain
            )
        elif succeeded and gain >= minimum_gain:
            if self.goal_target is not None:
                self.visited_goals.append(self.goal_target)
            self._publish_status(
                'frontier reached; discovered %d terrain cells' % gain
            )
        else:
            stagnant = succeeded and gain < minimum_gain
            self._record_failed_goal(stagnant)
            self._publish_status(
                'frontier exhausted: status=%d map_gain=%d' % (status, gain)
            )
        self.active_goal = None
        self.cancel_pending = False
        self.goal_target = None
        self.goal_kind = None
        self.goal_started = 0.0
        self.goal_unsafe_cycles = 0
        self.last_plan_time = 0.0

    def _record_failed_goal(self, stagnant: bool):
        if (
            self.goal_target is None
            or self.goal_kind not in ('frontier', 'continuation')
        ):
            return
        failed_at = time.monotonic()
        self.failed_goals.append((*self.goal_target, failed_at))
        if stagnant:
            # Several entries enlarge only genuinely uninformative frontiers.
            failed_radius = float(
                self.get_parameter('failed_goal_radius_m').value
            )
            stagnant_radius = float(
                self.get_parameter('stagnant_goal_radius_m').value
            )
            if stagnant_radius > failed_radius:
                angle_count = 8
                ring_radius = stagnant_radius - failed_radius
                for index in range(angle_count):
                    angle = 2.0 * math.pi * index / angle_count
                    self.failed_goals.append((
                        self.goal_target[0]
                        + ring_radius * math.cos(angle),
                        self.goal_target[1]
                        + ring_radius * math.sin(angle),
                        failed_at,
                    ))
        self.failed_goals = self.failed_goals[-256:]
        self.goal_target = None
        self.last_plan_time = 0.0

    def _feedback_callback(self, feedback_message):
        del feedback_message

    def _publish_markers(self, candidates: Sequence[Candidate]):
        header = self.grid.header
        if not header.frame_id:
            header.frame_id = 'map'
        markers = MarkerArray()

        frontiers = Marker()
        frontiers.header = header
        frontiers.ns = 'safe_reachable_frontiers'
        frontiers.id = 0
        frontiers.type = Marker.POINTS
        frontiers.action = Marker.ADD
        frontiers.scale.x = 0.08
        frontiers.scale.y = 0.08
        frontiers.color = ColorRGBA(r=0.1, g=0.9, b=0.25, a=0.9)
        for _score, _distance, row, column in candidates[:1500]:
            x, y = _map_point(self.grid, row, column)
            frontiers.points.append(Point(x=x, y=y, z=0.05))
        markers.markers.append(frontiers)

        blocked = Marker()
        blocked.header = header
        blocked.ns = 'exhausted_frontiers'
        blocked.id = 1
        blocked.type = Marker.SPHERE_LIST
        blocked.action = Marker.ADD
        blocked.scale.x = 0.16
        blocked.scale.y = 0.16
        blocked.scale.z = 0.16
        blocked.color = ColorRGBA(r=0.9, g=0.15, b=0.1, a=0.85)
        for x, y, _radius in self._failed_exclusions(time.monotonic()):
            blocked.points.append(Point(x=x, y=y, z=0.10))
        markers.markers.append(blocked)

        target = Marker()
        target.header = header
        target.ns = 'active_frontier_goal'
        target.id = 2
        target.type = Marker.SPHERE
        target.scale.x = 0.24
        target.scale.y = 0.24
        target.scale.z = 0.24
        target.color = ColorRGBA(r=1.0, g=0.75, b=0.05, a=0.95)
        if self.goal_target is None:
            target.action = Marker.DELETE
        else:
            target.action = Marker.ADD
            target.pose.position = Point(
                x=self.goal_target[0], y=self.goal_target[1], z=0.12
            )
            target.pose.orientation.w = 1.0
        markers.markers.append(target)
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = TerrainExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
