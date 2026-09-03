#!/usr/bin/python3
"""Explore an unknown SLAM map through free/unknown frontiers.

The node deliberately sends ordinary NavigateToPose goals.  This keeps RViz's
Nav2 Goal tool and autonomous exploration on the same action interface.
"""

import math
import time
from collections import deque
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray 

Cell = Tuple[int, int]
Point2 = Tuple[float, float]


@dataclass
class FrontierCandidate:
    x: float
    y: float
    size: int
    cell: Cell


def _neighbors(cell: Cell, width: int, height: int) -> Iterable[Cell]:
    x, y = cell
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            nx = x + dx
            ny = y + dy
            if 0 <= nx < width and 0 <= ny < height:
                yield nx, ny


def find_frontier_cells(
    data: Sequence[int], width: int, height: int, free_threshold: int = 50
) -> Tuple[Set[Cell], Dict[Cell, Set[Cell]]]:
    """Return unknown cells touching free space and their adjacent free cells."""
    frontiers: Set[Cell] = set()
    adjacent_free: Dict[Cell, Set[Cell]] = {}
    for y in range(height):
        for x in range(width):
            index = y * width + x
            if index >= len(data) or data[index] < 0 or data[index] >= free_threshold:
                continue
            for neighbor in _neighbors((x, y), width, height):
                nx, ny = neighbor
                neighbor_index = ny * width + nx
                if neighbor_index >= len(data) or data[neighbor_index] >= 0:
                    continue
                frontiers.add(neighbor)
                adjacent_free.setdefault(neighbor, set()).add((x, y))
    return frontiers, adjacent_free


def cluster_frontier_cells(
    frontier_cells: Set[Cell], width: int, height: int
) -> List[Set[Cell]]:
    """Group touching frontier cells so one goal represents each open region."""
    clusters: List[Set[Cell]] = []
    remaining = set(frontier_cells)
    while remaining:
        seed = remaining.pop()
        cluster = {seed}
        pending = [seed]
        while pending:
            current = pending.pop()
            for neighbor in _neighbors(current, width, height):
                if neighbor in remaining:
                    remaining.remove(neighbor)
                    cluster.add(neighbor)
                    pending.append(neighbor)
        clusters.append(cluster)
    return clusters


def _cell_index(cell: Cell, width: int) -> int:
    return cell[1] * width + cell[0]


def _map_point(grid: OccupancyGrid, cell: Cell) -> Point2:
    resolution = float(grid.info.resolution)
    local_x = (cell[0] + 0.5) * resolution
    local_y = (cell[1] + 0.5) * resolution
    orientation = grid.info.origin.orientation
    yaw = math.atan2(
        2.0 * orientation.w * orientation.z,
        1.0 - 2.0 * orientation.z * orientation.z,
    )
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    return (
        grid.info.origin.position.x + cos_yaw * local_x - sin_yaw * local_y,
        grid.info.origin.position.y + sin_yaw * local_x + cos_yaw * local_y,
    )


def _map_cell(grid: OccupancyGrid, point: Point2) -> Optional[Cell]:
    """Convert a world point back into the current occupancy-grid cell."""
    resolution = float(grid.info.resolution)
    if resolution <= 0.0:
        return None
    orientation = grid.info.origin.orientation
    yaw = math.atan2(
        2.0 * orientation.w * orientation.z,
        1.0 - 2.0 * orientation.z * orientation.z,
    )
    dx = point[0] - grid.info.origin.position.x
    dy = point[1] - grid.info.origin.position.y
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    cell = (
        math.floor((cos_yaw * dx + sin_yaw * dy) / resolution),
        math.floor((-sin_yaw * dx + cos_yaw * dy) / resolution),
    )
    if not (0 <= cell[0] < grid.info.width and 0 <= cell[1] < grid.info.height):
        return None
    return cell


def frontier_candidates(
    grid: OccupancyGrid,
    min_cluster_size: int = 5,
    free_threshold: int = 50,
    max_candidates_per_cluster: int = 8,
    goal_inset_m: float = 0.9,
    obstacle_clearance_m: float = 0.0,
    occupied_threshold: int = 65,
    max_frontier_clusters: int = 12,
    frontier_clearance_m: float = 0.0,
) -> Tuple[List[FrontierCandidate], Set[Cell]]:
    """Build free-space goals for connected unknown frontier clusters.

    A single laser sweep often creates one large ring-shaped frontier.  Returning
    only its centroid would leave the explorer with one goal and no way to visit
    the remaining sides of the ring.  Sample several well-separated frontier
    cells instead, then move each goal inward through known free cells so the
    target does not sit directly beside the newly observed wall.
    """
    width = int(grid.info.width)
    height = int(grid.info.height)
    if width <= 0 or height <= 0 or grid.info.resolution <= 0.0:
        return [], set()
    frontiers, adjacent_free = find_frontier_cells(
        grid.data, width, height, free_threshold
    )
    candidates: List[FrontierCandidate] = []
    sample_count = max(1, int(max_candidates_per_cluster))
    inset_cells = max(
        0,
        int(math.ceil(float(goal_inset_m) / float(grid.info.resolution))),
        int(math.ceil(float(frontier_clearance_m) / float(grid.info.resolution))) + 1,
    )
    blocked_cells = _obstacle_clearance_cells(
        grid, obstacle_clearance_m, occupied_threshold
    )
    clusters = [
        cluster
        for cluster in cluster_frontier_cells(frontiers, width, height)
        if len(cluster) >= min_cluster_size
    ]
    clusters.sort(key=len, reverse=True)
    cluster_limit = max(1, int(max_frontier_clusters))
    seen_goal_cells: Set[Cell] = set()
    frontier_blocked_cells = _frontier_clearance_cells(
        grid, frontiers, frontier_clearance_m
    )
    for cluster in clusters[:cluster_limit]:
        free_cells: Set[Cell] = set()
        for cell in cluster:
            free_cells.update(adjacent_free.get(cell, set()))
        if not free_cells:
            continue
        samples = _sample_frontier_cells(cluster, sample_count)
        for frontier_cell in samples:
            seed_cells = set(adjacent_free.get(frontier_cell, set()))
            if not seed_cells:
                continue
            frontier_distance_cells = max(
                0,
                int(
                    math.ceil(
                        float(frontier_clearance_m)
                        / float(grid.info.resolution)
                    )
                ),
            )
            goal_cell = _inset_goal_cell(
                grid,
                seed_cells,
                inset_cells,
                free_threshold,
                obstacle_clearance_m,
                occupied_threshold,
                blocked_cells,
                frontier_blocked_cells,
                frontier_cell,
                frontier_distance_cells,
            )
            if goal_cell is None or goal_cell in seen_goal_cells:
                continue
            seen_goal_cells.add(goal_cell)
            x, y = _map_point(grid, goal_cell)
            candidates.append(FrontierCandidate(x, y, len(cluster), goal_cell))
    candidates.sort(key=lambda candidate: candidate.size, reverse=True)
    return candidates, frontiers


def _sample_frontier_cells(cluster: Set[Cell], sample_count: int) -> List[Cell]:
    """Select deterministic, well-separated representatives from a cluster."""
    ordered = sorted(cluster)
    if sample_count <= 1 or len(ordered) <= sample_count:
        return ordered
    centroid_x = sum(cell[0] for cell in ordered) / len(ordered)
    centroid_y = sum(cell[1] for cell in ordered) / len(ordered)
    selected = [min(
        ordered,
        key=lambda cell: (
            (cell[0] - centroid_x) ** 2 + (cell[1] - centroid_y) ** 2,
            cell[1],
            cell[0],
        ),
    )]
    remaining = set(ordered)
    remaining.remove(selected[0])
    while remaining and len(selected) < sample_count:
        next_cell = max(
            remaining,
            key=lambda cell: (
                min(
                    (cell[0] - chosen[0]) ** 2 + (cell[1] - chosen[1]) ** 2
                    for chosen in selected
                ),
                cell[1],
                cell[0],
            ),
        )
        selected.append(next_cell)
        remaining.remove(next_cell)
    return selected


def _inset_goal_cell(
    grid: OccupancyGrid,
    seed_cells: Set[Cell],
    max_inset_cells: int,
    free_threshold: int,
    obstacle_clearance_m: float,
    occupied_threshold: int,
    blocked_cells: Optional[Set[Cell]] = None,
    frontier_blocked_cells: Optional[Set[Cell]] = None,
    frontier_anchor: Optional[Cell] = None,
    min_frontier_distance_cells: int = 0,
) -> Optional[Cell]:
    """Move a frontier-adjacent seed inward while staying in known free space."""
    width = int(grid.info.width)
    height = int(grid.info.height)
    if max_inset_cells <= 0:
        if frontier_blocked_cells and any(
            cell in frontier_blocked_cells for cell in seed_cells
        ):
            return None
        if frontier_anchor is not None and min_frontier_distance_cells > 0:
            if any(
                math.hypot(
                    cell[0] - frontier_anchor[0],
                    cell[1] - frontier_anchor[1],
                )
                < min_frontier_distance_cells
                for cell in seed_cells
            ):
                return None
        return min(seed_cells)

    queue = deque((cell, 0) for cell in sorted(seed_cells))
    visited = set(seed_cells)
    safe_cells: List[Tuple[int, Cell]] = []
    while queue:
        cell, depth = queue.popleft()
        value_index = _cell_index(cell, width)
        if value_index >= len(grid.data) or not (
            0 <= grid.data[value_index] < free_threshold
        ):
            continue
        if blocked_cells is not None:
            safe = cell not in blocked_cells
        else:
            safe = not candidate_has_obstacle_nearby(
                grid, cell, obstacle_clearance_m, occupied_threshold
            )
        if frontier_blocked_cells is not None:
            safe = safe and cell not in frontier_blocked_cells
        if frontier_anchor is not None and min_frontier_distance_cells > 0:
            safe = safe and (
                math.hypot(
                    cell[0] - frontier_anchor[0],
                    cell[1] - frontier_anchor[1],
                )
                >= min_frontier_distance_cells
            )
        if safe:
            safe_cells.append((depth, cell))
        if depth >= max_inset_cells:
            continue
        for neighbor in _neighbors(cell, width, height):
            if neighbor in visited:
                continue
            neighbor_index = _cell_index(neighbor, width)
            if neighbor_index >= len(grid.data):
                continue
            if 0 <= grid.data[neighbor_index] < free_threshold:
                visited.add(neighbor)
                queue.append((neighbor, depth + 1))
    if safe_cells:
        safe_cells.sort(key=lambda value: (value[0], value[1][1], value[1][0]))
        return safe_cells[0][1]
    # A candidate that cannot satisfy the complete frontier mask is unsafe:
    # relaxing it for one sampled anchor could put the robot beside another
    # nearby unknown cell.
    if frontier_blocked_cells or (
        frontier_anchor is not None and min_frontier_distance_cells > 0
    ):
        return None
    return min(seed_cells)


def _frontier_clearance_cells(
    grid: OccupancyGrid,
    frontier_cells: Set[Cell],
    radius_m: float,
) -> Set[Cell]:
    """Return map cells that are too close to the currently unknown boundary."""
    resolution = float(grid.info.resolution)
    if resolution <= 0.0 or radius_m <= 0.0:
        return set()
    radius_cells = int(math.ceil(radius_m / resolution))
    offsets = [
        (dx, dy)
        for dy in range(-radius_cells, radius_cells + 1)
        for dx in range(-radius_cells, radius_cells + 1)
        if dx * dx + dy * dy <= radius_cells * radius_cells
    ]
    width = int(grid.info.width)
    height = int(grid.info.height)
    blocked: Set[Cell] = set()
    for frontier_x, frontier_y in frontier_cells:
        for dx, dy in offsets:
            x = frontier_x + dx
            y = frontier_y + dy
            if 0 <= x < width and 0 <= y < height:
                blocked.add((x, y))
    return blocked


def _obstacle_clearance_cells(
    grid: OccupancyGrid,
    radius_m: float,
    occupied_threshold: int = 65,
) -> Set[Cell]:
    """Dilate occupied cells once so every frontier search can reuse the result."""
    resolution = float(grid.info.resolution)
    if resolution <= 0.0:
        return set()
    radius_cells = int(math.ceil(max(0.0, radius_m) / resolution))
    offsets = [
        (dx, dy)
        for dy in range(-radius_cells, radius_cells + 1)
        for dx in range(-radius_cells, radius_cells + 1)
        if dx * dx + dy * dy <= radius_cells * radius_cells
    ]
    width = int(grid.info.width)
    height = int(grid.info.height)
    blocked: Set[Cell] = set()
    for index, value in enumerate(grid.data):
        if value < occupied_threshold:
            continue
        occupied_x = index % width
        occupied_y = index // width
        if occupied_y >= height:
            break
        for dx, dy in offsets:
            x = occupied_x + dx
            y = occupied_y + dy
            if 0 <= x < width and 0 <= y < height:
                blocked.add((x, y))
    return blocked


def candidate_has_obstacle_nearby(
    grid: OccupancyGrid,
    cell: Cell,
    radius_m: float,
    occupied_threshold: int = 65,
) -> bool:
    """Reject goals too close to occupied map cells before Nav2 inflation."""
    resolution = float(grid.info.resolution)
    if resolution <= 0.0:
        return True
    radius_cells = int(math.ceil(max(0.0, radius_m) / resolution))
    width = int(grid.info.width)
    height = int(grid.info.height)
    for dy in range(-radius_cells, radius_cells + 1):
        for dx in range(-radius_cells, radius_cells + 1):
            if dx * dx + dy * dy > radius_cells * radius_cells:
                continue
            x = cell[0] + dx
            y = cell[1] + dy
            if not (0 <= x < width and 0 <= y < height):
                continue
            index = _cell_index((x, y), width)
            if index >= len(grid.data):
                continue
            value = grid.data[index]
            if value >= occupied_threshold:
                return True
    return False


def point_has_obstacle_nearby(
    grid: OccupancyGrid,
    point: Point2,
    clearance_m: float,
    occupied_threshold: int = 65,
) -> bool:
    """Recheck a world-frame goal against the latest resized SLAM map."""
    cell = _map_cell(grid, point)
    return cell is not None and candidate_has_obstacle_nearby(
        grid, cell, clearance_m, occupied_threshold
    )


def staging_candidate(
    grid: OccupancyGrid,
    start: Point2,
    target: FrontierCandidate,
    max_leg_m: float,
    free_threshold: int = 50,
    obstacle_clearance_m: float = 0.0,
    occupied_threshold: int = 65,
    frontier_cells: Optional[Set[Cell]] = None,
    frontier_clearance_m: float = 0.0,
) -> Optional[FrontierCandidate]:
    """Shorten a distant frontier goal along reachable, known free cells."""
    if max_leg_m <= 0.0 or math.hypot(target.x - start[0], target.y - start[1]) <= max_leg_m:
        return target
    start_cell = _map_cell(grid, start)
    if start_cell is None:
        return None
    width = int(grid.info.width)
    height = int(grid.info.height)
    blocked = _obstacle_clearance_cells(
        grid, obstacle_clearance_m, occupied_threshold
    )
    blocked.discard(start_cell)
    frontier_blocked = _frontier_clearance_cells(
        grid, frontier_cells or set(), frontier_clearance_m
    )

    parents: Dict[Cell, Optional[Cell]] = {start_cell: None}
    pending = deque([start_cell])
    while pending and target.cell not in parents:
        cell = pending.popleft()
        for neighbor in _neighbors(cell, width, height):
            if neighbor in parents or neighbor in blocked:
                continue
            index = _cell_index(neighbor, width)
            if index >= len(grid.data) or not (
                0 <= grid.data[index] < free_threshold
            ):
                continue
            parents[neighbor] = cell
            pending.append(neighbor)
    if target.cell not in parents:
        return None

    path = []
    cell: Optional[Cell] = target.cell
    while cell is not None:
        path.append(cell)
        cell = parents[cell]
    path.reverse()

    resolution = float(grid.info.resolution)
    travelled = 0.0
    selected: Optional[Cell] = None
    for previous, cell in zip(path, path[1:]):
        travelled += resolution * math.hypot(
            cell[0] - previous[0], cell[1] - previous[1]
        )
        if travelled > max_leg_m:
            break
        if cell not in frontier_blocked:
            selected = cell
    if selected is None:
        return None
    x, y = _map_point(grid, selected)
    return FrontierCandidate(x, y, target.size, selected)


def _transform_xy(transform, point: Point2) -> Point2:
    """Apply a TF transform to a planar point without a geometry-msg helper."""
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    x, y = point
    # Quaternion-vector multiplication for z=0.0, retaining roll/pitch safety.
    qx, qy, qz, qw = rotation.x, rotation.y, rotation.z, rotation.w
    tx = (1.0 - 2.0 * (qy * qy + qz * qz)) * x
    ty = 2.0 * (qx * qy + qz * qw) * x
    tx += 2.0 * (qx * qy - qz * qw) * y
    ty += (1.0 - 2.0 * (qx * qx + qz * qz)) * y
    return translation.x + tx, translation.y + ty


def approach_yaw(start: Point2, goal: Point2) -> float:
    """Orient a frontier goal along the direct approach direction."""
    return math.atan2(goal[1] - start[1], goal[0] - start[0])


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('action_name', '/navigate_to_pose')
        self.declare_parameter('update_period_sec', 2.0)
        self.declare_parameter('min_cluster_size', 5)
        self.declare_parameter('free_threshold', 50)
        self.declare_parameter('occupied_threshold', 65)
        self.declare_parameter('robot_radius_m', 0.32)
        self.declare_parameter('obstacle_margin_m', 0.18)
        self.declare_parameter('min_goal_distance_m', 0.65)
        self.declare_parameter('fallback_goal_distance_m', 0.25)
        self.declare_parameter('max_goal_distance_m', 5.0)
        self.declare_parameter('max_navigation_leg_m', 2.5)
        self.declare_parameter('max_frontier_clusters', 12)
        self.declare_parameter('max_candidates_per_cluster', 8)
        self.declare_parameter('goal_inset_m', 0.9)
        self.declare_parameter('frontier_clearance_m', 0.25)
        self.declare_parameter('visited_goal_radius_m', 0.55)
        self.declare_parameter('goal_timeout_sec', 90.0)
        self.declare_parameter('range_jump_threshold_m', 0.55)
        self.declare_parameter('range_jump_neighbor_gap', 4)
        self.declare_parameter('jump_goal_weight', 3.0)
        self.declare_parameter('publish_markers', True)

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_subscription = self.create_subscription(
            OccupancyGrid,
            str(self.get_parameter('map_topic').value),
            self._map_callback,
            map_qos,
        )
        self.scan_subscription = self.create_subscription(
            LaserScan,
            str(self.get_parameter('scan_topic').value),
            self._scan_callback,
            qos_profile_sensor_data,
        )
        self.action_client = ActionClient(
            self,
            NavigateToPose,
            str(self.get_parameter('action_name').value),
        )
        self.marker_publisher = self.create_publisher(
            MarkerArray, '/exploration/markers', QoSProfile(depth=1)
        )
        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(
            float(self.get_parameter('update_period_sec').value), self._tick
        )

        self.latest_map: Optional[OccupancyGrid] = None
        self.frontier_cells: Set[Cell] = set()
        self.jump_points: List[Point2] = []
        self.goal_handle = None
        self.goal_cancel_pending = False
        self.goal_request_pending = False
        self.active_goal_point: Optional[Point2] = None
        self.goal_started_at = 0.0
        self.visited_goals: List[Point2] = []
        self.last_no_frontier_log = 0.0
        self.last_server_log = 0.0
        self.last_map_log = 0.0
        self.last_filter_stats = {
            'too_close': 0,
            'too_far': 0,
            'visited': 0,
            'obstacle': 0,
            'accepted': 0,
            'fallback': 0,
        }
        self.get_logger().info('frontier explorer ready; goals use /navigate_to_pose')

    def _map_callback(self, message: OccupancyGrid):
        self.latest_map = message

    def _scan_callback(self, scan: LaserScan):
        ranges = list(scan.ranges)
        if len(ranges) < 2:
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                'map', scan.header.frame_id, scan.header.stamp,
                timeout=Duration(seconds=0.05),
            )
        except TransformException:
            return
        max_gap = max(1, int(self.get_parameter('range_jump_neighbor_gap').value))
        threshold = float(self.get_parameter('range_jump_threshold_m').value)
        jump_points: List[Point2] = []
        finite = [
            index for index, value in enumerate(ranges)
            if math.isfinite(value) and value >= scan.range_min
        ]
        for left_position, left_index in enumerate(finite):
            for right_index in finite[left_position + 1:]:
                if right_index - left_index > max_gap:
                    break
                left_range = ranges[left_index]
                right_range = ranges[right_index]
                if abs(left_range - right_range) < threshold:
                    continue
                far_index = left_index if left_range > right_range else right_index
                far_range = max(left_range, right_range)
                inset = min(0.45, max(0.08, 0.35 * threshold))
                target_range = max(scan.range_min, far_range - inset)
                angle = scan.angle_min + far_index * scan.angle_increment
                jump_points.append(
                    _transform_xy(
                        transform,
                        (
                            target_range * math.cos(angle),
                            target_range * math.sin(angle),
                        ),
                    )
                )
                if len(jump_points) >= 64:
                    break
            if len(jump_points) >= 64:
                break
        self.jump_points = jump_points

    def _robot_pose(self) -> Optional[Point2]:
        try:
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', Time(),
                timeout=Duration(seconds=0.05),
            )
        except TransformException:
            return None
        return transform.transform.translation.x, transform.transform.translation.y

    def _visited(self, point: Point2) -> bool:
        radius = float(self.get_parameter('visited_goal_radius_m').value)
        return any(math.hypot(point[0] - x, point[1] - y) < radius
                   for x, y in self.visited_goals)

    def _rank_candidates(
        self, candidates: List[FrontierCandidate], pose: Point2
    ) -> List[FrontierCandidate]:
        min_distance = float(self.get_parameter('min_goal_distance_m').value)
        max_distance = float(self.get_parameter('max_goal_distance_m').value)
        obstacle_radius = (
            float(self.get_parameter('robot_radius_m').value)
            + float(self.get_parameter('obstacle_margin_m').value)
        )
        jump_weight = float(self.get_parameter('jump_goal_weight').value)
        filter_stats = {
            'too_close': 0,
            'too_far': 0,
            'visited': 0,
            'obstacle': 0,
            'accepted': 0,
            'fallback': 0,
        }
        ranked = []
        safe_close = []
        for candidate in candidates:
            distance = math.hypot(candidate.x - pose[0], candidate.y - pose[1])
            if distance > max_distance:
                filter_stats['too_far'] += 1
                continue
            if self._visited((candidate.x, candidate.y)):
                filter_stats['visited'] += 1
                continue
            if self.latest_map is not None and candidate_has_obstacle_nearby(
                self.latest_map, candidate.cell, obstacle_radius,
                int(self.get_parameter('occupied_threshold').value),
            ):
                filter_stats['obstacle'] += 1
                continue
            if distance < min_distance:
                filter_stats['too_close'] += 1
                safe_close.append((distance, candidate))
                continue
            jump_distance = min(
                (math.hypot(candidate.x - x, candidate.y - y)
                 for x, y in self.jump_points),
                default=2.0,
            )
            score = float(candidate.size) + jump_weight * math.exp(-jump_distance)
            ranked.append((score, distance, candidate))
            filter_stats['accepted'] += 1
        if not ranked and safe_close:
            fallback_distance = max(
                0.0,
                float(self.get_parameter('fallback_goal_distance_m').value),
            )
            eligible = [
                (distance, candidate)
                for distance, candidate in safe_close
                if distance >= fallback_distance
            ]
            if eligible:
                # Keep the frontier-clearance check above intact, but allow a
                # short first move when the initial map is too small to offer
                # a goal beyond min_goal_distance_m.
                distance, candidate = max(eligible, key=lambda value: value[0])
                jump_distance = min(
                    (math.hypot(candidate.x - x, candidate.y - y)
                     for x, y in self.jump_points),
                    default=2.0,
                )
                score = float(candidate.size) + jump_weight * math.exp(-jump_distance)
                ranked.append((score, distance, candidate))
                filter_stats['accepted'] += 1
                filter_stats['fallback'] = 1
        self.last_filter_stats = filter_stats
        ranked.sort(key=lambda value: (-value[0], value[1]))
        return [value[2] for value in ranked]

    def _publish_markers(self, candidates: List[FrontierCandidate]):
        if not bool(self.get_parameter('publish_markers').value):
            return
        marker_array = MarkerArray()
        frontier = Marker()
        frontier.header.frame_id = 'map'
        frontier.ns = 'frontier_cells'
        frontier.id = 0
        frontier.type = Marker.POINTS
        frontier.action = Marker.ADD
        frontier.scale.x = 0.06
        frontier.scale.y = 0.06
        frontier.color.r = 0.1
        frontier.color.g = 0.9
        frontier.color.b = 0.2
        frontier.color.a = 0.9
        if self.latest_map is not None:
            for cell in self.frontier_cells:
                x, y = _map_point(self.latest_map, cell)
                frontier.points.append(Point(x=x, y=y, z=0.04))
        marker_array.markers.append(frontier)

        goals = Marker()
        goals.header.frame_id = 'map'
        goals.ns = 'frontier_goals'
        goals.id = 1
        goals.type = Marker.SPHERE_LIST
        goals.action = Marker.ADD
        goals.scale.x = 0.18
        goals.scale.y = 0.18
        goals.scale.z = 0.18
        goals.color.r = 1.0
        goals.color.g = 0.75
        goals.color.b = 0.05
        goals.color.a = 0.95
        for candidate in candidates:
            goals.points.append(Point(x=candidate.x, y=candidate.y, z=0.12))
        marker_array.markers.append(goals)

        jumps = Marker()
        jumps.header.frame_id = 'map'
        jumps.ns = 'range_jumps'
        jumps.id = 2
        jumps.type = Marker.SPHERE_LIST
        jumps.action = Marker.ADD
        jumps.scale.x = 0.11
        jumps.scale.y = 0.11
        jumps.scale.z = 0.11
        jumps.color.r = 0.1
        jumps.color.g = 0.7
        jumps.color.b = 1.0
        jumps.color.a = 0.8
        for x, y in self.jump_points:
            jumps.points.append(Point(x=x, y=y, z=0.10))
        marker_array.markers.append(jumps)
        self.marker_publisher.publish(marker_array)

    def _tick(self):
        if self.latest_map is None:
            return
        if self.goal_handle is not None or self.goal_request_pending:
            if self.goal_handle is not None and not self.goal_cancel_pending:
                obstacle_radius = (
                    float(self.get_parameter('robot_radius_m').value)
                    + float(self.get_parameter('obstacle_margin_m').value)
                )
                if (
                    self.active_goal_point is not None
                    and point_has_obstacle_nearby(
                        self.latest_map,
                        self.active_goal_point,
                        obstacle_radius,
                        int(self.get_parameter('occupied_threshold').value),
                    )
                ):
                    self._cancel_active_goal(
                        'active frontier goal became unsafe; canceling'
                    )
                elif (
                    time.monotonic() - self.goal_started_at
                    > float(self.get_parameter('goal_timeout_sec').value)
                ):
                    self._cancel_active_goal(
                        'exploration goal timed out; canceling'
                    )
            return
        pose = self._robot_pose()
        if pose is None:
            return
        candidates, frontier_cells = frontier_candidates(
            self.latest_map,
            int(self.get_parameter('min_cluster_size').value),
            int(self.get_parameter('free_threshold').value),
            int(self.get_parameter('max_candidates_per_cluster').value),
            float(self.get_parameter('goal_inset_m').value),
            float(self.get_parameter('robot_radius_m').value)
            + float(self.get_parameter('obstacle_margin_m').value),
            int(self.get_parameter('occupied_threshold').value),
            int(self.get_parameter('max_frontier_clusters').value),
            float(self.get_parameter('frontier_clearance_m').value),
        )
        self.frontier_cells = frontier_cells
        ranked = self._rank_candidates(candidates, pose)
        self._publish_markers(ranked)
        if not ranked:
            now = time.monotonic()
            if now - self.last_no_frontier_log > 10.0:
                self.get_logger().info(
                    'no reachable frontier candidate yet '
                    '(frontiers=%d raw_candidates=%d accepted=%d '
                    'too_close=%d too_far=%d visited=%d obstacle=%d '
                    'pose=%.2f,%.2f)'
                    % (
                        len(frontier_cells),
                        len(candidates),
                        self.last_filter_stats['accepted'],
                        self.last_filter_stats['too_close'],
                        self.last_filter_stats['too_far'],
                        self.last_filter_stats['visited'],
                        self.last_filter_stats['obstacle'],
                        pose[0],
                        pose[1],
                    )
                )
                self.last_no_frontier_log = now
            return
        obstacle_radius = (
            float(self.get_parameter('robot_radius_m').value)
            + float(self.get_parameter('obstacle_margin_m').value)
        )
        navigation_candidate = None
        frontier_target = None
        for candidate in ranked:
            staged = staging_candidate(
                self.latest_map,
                pose,
                candidate,
                float(self.get_parameter('max_navigation_leg_m').value),
                int(self.get_parameter('free_threshold').value),
                obstacle_radius,
                int(self.get_parameter('occupied_threshold').value),
                frontier_cells,
                float(self.get_parameter('frontier_clearance_m').value),
            )
            if staged is not None:
                navigation_candidate = staged
                frontier_target = candidate
                break
        if navigation_candidate is None:
            self.get_logger().info('no known-free route to a frontier candidate yet')
            return
        if navigation_candidate.cell != frontier_target.cell:
            self.get_logger().info(
                'staging long frontier goal: leg=%.2f final_x=%.2f final_y=%.2f'
                % (
                    math.hypot(
                        navigation_candidate.x - pose[0],
                        navigation_candidate.y - pose[1],
                    ),
                    frontier_target.x,
                    frontier_target.y,
                )
            )
        self._send_goal(navigation_candidate, pose)

    def _send_goal(self, candidate: FrontierCandidate, pose: Point2):
        if not self.action_client.server_is_ready():
            now = time.monotonic()
            if now - self.last_server_log > 10.0:
                self.get_logger().info(
                    'waiting for Nav2 /navigate_to_pose action server'
                )
                self.last_server_log = now
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = candidate.x
        goal.pose.pose.position.y = candidate.y
        yaw = approach_yaw(pose, (candidate.x, candidate.y))
        goal.pose.pose.orientation.z = math.sin(0.5 * yaw)
        goal.pose.pose.orientation.w = math.cos(0.5 * yaw)
        self.active_goal_point = (candidate.x, candidate.y)
        self.goal_request_pending = True
        future = self.action_client.send_goal_async(
            goal, feedback_callback=self._feedback_callback
        )
        future.add_done_callback(self._goal_response_callback)
        self.get_logger().info(
            'exploring frontier: x=%.2f y=%.2f yaw=%.2f size=%d'
            % (candidate.x, candidate.y, yaw, candidate.size)
        )

    def _cancel_active_goal(self, reason: str):
        self.get_logger().warning(reason)
        self.goal_cancel_pending = True
        future = self.goal_handle.cancel_goal_async()
        future.add_done_callback(self._cancel_response_callback)

    def _cancel_response_callback(self, future):
        try:
            response = future.result()
        except Exception as error:
            self.get_logger().warning('goal cancellation failed: %s' % error)
            self.goal_cancel_pending = False
            return
        if not response.goals_canceling:
            self.get_logger().warning('Nav2 did not accept goal cancellation')
            self.goal_cancel_pending = False

    def _goal_response_callback(self, future):
        self.goal_request_pending = False
        self.goal_cancel_pending = False
        try:
            goal_handle = future.result()
        except Exception as error:
            self.get_logger().error('failed to send exploration goal: %s' % error)
            return
        if not goal_handle.accepted:
            self.get_logger().warning('Nav2 rejected exploration goal')
            return
        self.goal_handle = goal_handle
        self.goal_started_at = time.monotonic()
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._goal_result_callback)

    def _goal_result_callback(self, future):
        try:
            status = future.result().status
        except Exception as error:
            self.get_logger().warning('exploration result unavailable: %s' % error)
            status = GoalStatus.STATUS_UNKNOWN
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(
                'frontier goal reached; rescanning for new frontiers'
            )
        else:
            self.get_logger().warning('frontier goal finished with status %d' % status)
        if self.active_goal_point is not None:
            self.visited_goals.append(self.active_goal_point)
        self.goal_cancel_pending = False
        self.goal_handle = None
        self.active_goal_point = None

    def _feedback_callback(self, feedback_message):
        # Nav2 feedback is intentionally not logged at sensor frequency.
        del feedback_message


def main(args=None):
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
