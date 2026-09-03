"""Autonomous frontier explorer for the standalone terrain map."""

import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Quaternion
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


NEIGHBORS = (
    (-1, -1), (-1, 0), (-1, 1), (0, -1),
    (0, 1), (1, -1), (1, 0), (1, 1),
)


def safe_frontier_candidates(
    grid: OccupancyGrid,
    robot_x: float,
    robot_y: float,
    clearance_m: float,
    max_cost: int = 70,
):
    """Return known-free staging cells and their adjacent unknown cells."""
    width = int(grid.info.width)
    height = int(grid.info.height)
    if width <= 0 or height <= 0 or len(grid.data) != width * height:
        return []
    costs = np.asarray(grid.data, dtype=np.int16).reshape(height, width)
    free = (costs >= 0) & (costs < max_cost)
    unknown = costs < 0
    if not np.any(free) or not np.any(unknown):
        return []

    # A breadth-first distance field from unknown cells prevents goals from
    # being placed on the edge itself. It also avoids assuming anything about
    # the unobserved side of the map.
    distance = np.full((height, width), -1, dtype=np.int16)
    queue = deque()
    for row, column in zip(*np.nonzero(unknown)):
        distance[row, column] = 0
        queue.append((int(row), int(column)))
    while queue:
        row, column = queue.popleft()
        next_distance = int(distance[row, column]) + 1
        for dy, dx in NEIGHBORS:
            next_row = row + dy
            next_column = column + dx
            if not (0 <= next_row < height and 0 <= next_column < width):
                continue
            if distance[next_row, next_column] < 0:
                distance[next_row, next_column] = next_distance
                queue.append((next_row, next_column))

    clearance_cells = max(1, int(math.ceil(clearance_m / grid.info.resolution)))
    frontier = []
    for row, column in zip(*np.nonzero(free)):
        row = int(row)
        column = int(column)
        if distance[row, column] < clearance_cells:
            continue
        unknown_neighbors = []
        for dy, dx in NEIGHBORS:
            next_row = row + dy
            next_column = column + dx
            if (
                0 <= next_row < height
                and 0 <= next_column < width
                and unknown[next_row, next_column]
            ):
                unknown_neighbors.append((next_row, next_column))
        # The unknown boundary is reached after the safety band, not at the
        # goal cell. Search a short band behind it for a useful vantage point.
        if unknown_neighbors or distance[row, column] == clearance_cells:
            center_x = grid.info.origin.position.x + (
                column + 0.5
            ) * grid.info.resolution
            center_y = grid.info.origin.position.y + (
                row + 0.5
            ) * grid.info.resolution
            distance_to_robot = math.hypot(center_x - robot_x, center_y - robot_y)
            gain = len(unknown_neighbors) + 0.25 * max(
                0, 8 - int(distance[row, column])
            )
            frontier.append((gain, -distance_to_robot, row, column))
    frontier.sort(reverse=True)
    return frontier


class TerrainExplorer(Node):
    def __init__(self):
        super().__init__('terrain_explorer')
        self.declare_parameter('costmap_topic', '/terrain_map/costmap')
        self.declare_parameter('odometry_topic', '/terrain/odometry_3d')
        self.declare_parameter('action_name', '/navigate_to_pose')
        self.declare_parameter('frontier_clearance_m', 0.50)
        self.declare_parameter('goal_replan_period', 3.0)
        self.declare_parameter('goal_timeout_s', 90.0)
        self.declare_parameter('max_cost', 70)
        self.declare_parameter('enabled', True)

        self.grid = None
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.active_goal = None
        self.goal_started = None
        self.last_plan_time = 0.0
        self.costmap_sub = self.create_subscription(
            OccupancyGrid,
            self.get_parameter('costmap_topic').value,
            self._costmap_callback,
            1,
        )
        self.create_subscription(
            Odometry,
            self.get_parameter('odometry_topic').value,
            self._odometry_callback,
            10,
        )
        self.action_client = ActionClient(
            self, NavigateToPose, self.get_parameter('action_name').value
        )
        self.marker_pub = self.create_publisher(
            MarkerArray, '/terrain_explorer/frontiers', 1
        )
        self.create_timer(1.0, self._tick)

    def _costmap_callback(self, message):
        self.grid = message

    def _odometry_callback(self, message):
        self.robot_x = message.pose.pose.position.x
        self.robot_y = message.pose.pose.position.y

    def _tick(self):
        if not self.get_parameter('enabled').value or self.grid is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.active_goal is not None:
            if self.goal_started is not None and now - self.goal_started > float(
                self.get_parameter('goal_timeout_s').value
            ):
                self.get_logger().warning('frontier goal timed out; canceling')
                self.active_goal.cancel_goal_async()
                self.active_goal = None
            return
        if now - self.last_plan_time < float(
            self.get_parameter('goal_replan_period').value
        ):
            return
        candidates = safe_frontier_candidates(
            self.grid,
            self.robot_x,
            self.robot_y,
            float(self.get_parameter('frontier_clearance_m').value),
            int(self.get_parameter('max_cost').value),
        )
        self._publish_markers(candidates)
        self.last_plan_time = now
        if not candidates:
            return
        _gain, _distance, row, column = candidates[0]
        x = self.grid.info.origin.position.x + (
            column + 0.5
        ) * self.grid.info.resolution
        y = self.grid.info.origin.position.y + (
            row + 0.5
        ) * self.grid.info.resolution
        yaw = math.atan2(y - self.robot_y, x - self.robot_x)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.grid.header.frame_id or 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation = Quaternion(
            z=math.sin(yaw * 0.5), w=math.cos(yaw * 0.5)
        )
        if not self.action_client.wait_for_server(timeout_sec=0.2):
            return
        self.get_logger().info(
            'exploring safe frontier staging cell (%.2f, %.2f), clearance %.2f m'
            % (x, y, float(self.get_parameter('frontier_clearance_m').value))
        )
        future = self.action_client.send_goal_async(
            goal, feedback_callback=self._feedback_callback
        )
        future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warning('frontier goal rejected')
            return
        self.active_goal = goal_handle
        self.goal_started = self.get_clock().now().nanoseconds * 1e-9
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._goal_result_callback)

    def _goal_result_callback(self, _future):
        self.active_goal = None
        self.goal_started = None
        self.last_plan_time = 0.0

    def _feedback_callback(self, _feedback):
        pass

    def _publish_markers(self, candidates):
        markers = MarkerArray()
        frontier_marker = Marker()
        frontier_marker.header = self.grid.header
        frontier_marker.ns = 'safe_frontiers'
        frontier_marker.id = 0
        frontier_marker.type = Marker.POINTS
        frontier_marker.action = Marker.ADD
        frontier_marker.scale.x = 0.08
        frontier_marker.scale.y = 0.08
        frontier_marker.color = ColorRGBA(r=0.1, g=0.9, b=0.25, a=0.9)
        for _gain, _distance, row, column in candidates:
            frontier_marker.points.append(Point(
                x=self.grid.info.origin.position.x + (
                    column + 0.5
                ) * self.grid.info.resolution,
                y=self.grid.info.origin.position.y + (
                    row + 0.5
                ) * self.grid.info.resolution,
                z=0.05,
            ))
        markers.markers.append(frontier_marker)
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
        rclpy.shutdown()
