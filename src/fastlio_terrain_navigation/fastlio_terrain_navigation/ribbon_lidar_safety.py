"""Conservative local obstacle checks for the ribbon follower."""

import math

import numpy as np
from scipy.spatial import cKDTree

from .red_boundary_core import (
    FollowCommand,
    command_stays_inside_corridor,
    sample_unicycle_trajectory,
)


def lidar_stamp_is_fresh(stamp_ns, now_ns, timeout_s):
    """Reject a cloud from another clock domain, the future or the past."""
    return (
        stamp_ns > 0
        and 0 <= now_ns - stamp_ns <= timeout_s * 1_000_000_000
    )


def filter_robot_footprint_returns(
    points, footprint_front, footprint_rear, footprint_half_width,
):
    """Remove lidar returns originating inside the robot body footprint."""
    xyz = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    if not np.isfinite(xyz).all():
        return np.ascontiguousarray(xyz)
    inside_body = (
        (xyz[:, 0] >= -float(footprint_rear))
        & (xyz[:, 0] <= float(footprint_front))
        & (np.abs(xyz[:, 1]) <= float(footprint_half_width))
    )
    return np.ascontiguousarray(xyz[~inside_body])


def filter_isolated_obstacle_returns(points, radius, minimum_neighbors):
    """Reject isolated range noise while retaining dense obstacle surfaces."""
    xyz = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    required = max(1, int(minimum_neighbors))
    if xyz.shape[0] < required or radius <= 0.0:
        return (
            np.empty((0, 3), dtype=np.float32)
            if xyz.shape[0] < required
            else np.ascontiguousarray(xyz)
        )
    if not np.isfinite(xyz).all():
        return np.ascontiguousarray(xyz)
    tree = cKDTree(xyz)
    counts = tree.query_ball_point(
        xyz, r=float(radius), return_length=True
    )
    return np.ascontiguousarray(xyz[np.asarray(counts) >= required])


def forward_obstacle_clearance(
    points, corridor, footprint_front, footprint_half_width,
    obstacle_margin, maximum_distance=None,
):
    """Distance from the body's front to the nearest in-path obstacle."""
    if corridor is None or points is None:
        return -math.inf
    xyz = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    if not np.isfinite(xyz).all():
        return -math.inf
    ahead = xyz[:, 0] >= footprint_front
    if maximum_distance is not None:
        ahead &= xyz[:, 0] <= footprint_front + maximum_distance
    if not np.any(ahead):
        return math.inf
    xyz = xyz[ahead]
    center = np.array([
        0.5 * (corridor.left.y_at(x) + corridor.right.y_at(x))
        for x in xyz[:, 0]
    ])
    in_path = np.abs(xyz[:, 1] - center) <= (
        footprint_half_width + obstacle_margin
    )
    if not np.any(in_path):
        return math.inf
    return float(np.min(xyz[in_path, 0]) - footprint_front)


def standoff_reached_or_latched(
    previously_latched, clearance, standoff_distance, reaction_allowance,
):
    """Once reached, the standoff goal cannot clear due to a missing return."""
    return bool(
        previously_latched
        or (
            standoff_distance > 0.0
            and clearance <= standoff_distance + reaction_allowance
        )
    )


def obstacle_sweep_clear(
    points, linear_x, angular_z, front, rear, half_width,
    obstacle_margin, horizon,
):
    """Check 3D-filtered obstacle XY points against a swept body rectangle."""
    xy = np.asarray(points, dtype=np.float32).reshape(-1, 3)[:, :2]
    if not np.isfinite(xy).all():
        return False
    for x, y, yaw in sample_unicycle_trajectory(
        linear_x, angular_z, horizon
    ):
        cosine, sine = math.cos(yaw), math.sin(yaw)
        dx, dy = xy[:, 0] - x, xy[:, 1] - y
        local_x = cosine * dx + sine * dy
        local_y = -sine * dx + cosine * dy
        collision = (
            (local_x >= -rear - obstacle_margin)
            & (local_x <= front + obstacle_margin)
            & (np.abs(local_y) <= half_width + obstacle_margin)
        )
        if np.any(collision):
            return False
    return True


def avoid_obstacles(
    command, corridor, points, front=0.45, rear=0.45,
    half_width=0.36, boundary_margin=0.18,
    obstacle_margin=0.20, horizon=4.0, max_angular_speed=0.8,
    rotation_horizon=0.35,
):
    """Try bounded steering only when the current ribbon command is blocked."""
    if not command.safe or (
        command.linear_x <= 0.0 and abs(command.angular_z) <= 1e-6
    ):
        return command
    if corridor is None or points is None:
        return FollowCommand(0.0, 0.0, False, 'lidar_unavailable')
    points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    if not np.isfinite(points).all():
        return FollowCommand(0.0, 0.0, False, 'lidar_unavailable')
    body_radius = max(
        math.hypot(front, half_width), math.hypot(rear, half_width)
    )
    relevant_range = (
        body_radius + obstacle_margin + abs(command.linear_x) * horizon
    )
    points = points[
        np.sum(points[:, :2] ** 2, axis=1) <= relevant_range ** 2
    ]

    sweep_horizon = (
        max(0.05, float(rotation_horizon))
        if command.linear_x <= 0.0 else horizon
    )

    def is_clear(angular):
        return (
            command_stays_inside_corridor(
                corridor, command.linear_x, angular, front, rear,
                half_width, boundary_margin, sweep_horizon,
            )
            and obstacle_sweep_clear(
                points, command.linear_x, angular, front, rear,
                half_width, obstacle_margin, sweep_horizon,
            )
        )

    if is_clear(command.angular_z):
        return command
    if command.linear_x <= 0.0:
        return FollowCommand(0.0, 0.0, False, 'lidar_obstacle_stop')
    for deviation in (0.15, 0.30, 0.45, 0.60):
        for sign in (1.0, -1.0):
            angular = command.angular_z + sign * deviation
            if abs(angular) <= max_angular_speed and is_clear(angular):
                return FollowCommand(
                    command.linear_x, angular, True, 'lidar_obstacle_avoidance'
                )
    return FollowCommand(0.0, 0.0, False, 'lidar_obstacle_stop')
