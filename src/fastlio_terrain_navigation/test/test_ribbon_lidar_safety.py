import math
from pathlib import Path

import numpy as np

from fastlio_terrain_navigation.red_boundary_core import (
    FollowCommand,
    GroundBoundary,
    GroundCorridor,
    command_stays_inside_corridor,
)
from fastlio_terrain_navigation.ribbon_lidar_safety import (
    avoid_obstacles,
    filter_isolated_obstacle_returns,
    filter_robot_footprint_returns,
    forward_obstacle_clearance,
    lidar_stamp_is_fresh,
    obstacle_sweep_clear,
    standoff_reached_or_latched,
)


def corridor(width=2.0):
    return GroundCorridor(
        left=GroundBoundary(0.0, width / 2, 0.0, 4.0, 0.01),
        right=GroundBoundary(0.0, -width / 2, 0.0, 4.0, 0.01),
        lookahead_x=1.5, center_offset=0.0, heading_error=0.0,
        minimum_width=width, confidence=0.9,
    )


def test_head_on_obstacle_stops_instead_of_crossing_ribbon():
    command = FollowCommand(0.10, 0.0, True, 'tracking_metric_corridor')
    obstacle = np.array([[0.8, 0.0, 0.4]], dtype=np.float32)

    result = avoid_obstacles(command, corridor(), obstacle)

    assert not result.safe
    assert result.reason == 'lidar_obstacle_stop'
    assert result.linear_x == result.angular_z == 0.0


def test_offset_obstacle_is_avoided_within_ribbon_corridor():
    command = FollowCommand(0.10, 0.0, True, 'tracking_metric_corridor')
    obstacle = np.array([[0.8, 0.54, 0.4]], dtype=np.float32)

    result = avoid_obstacles(command, corridor(), obstacle)

    assert result.safe
    assert math.isclose(result.linear_x, 0.10)
    assert result.angular_z < 0.0
    assert result.reason == 'lidar_obstacle_avoidance'
    assert command_stays_inside_corridor(
        corridor(), 0.10, result.angular_z, 0.45, 0.45, 0.36,
        0.18, 4.0,
    )
    assert obstacle_sweep_clear(
        obstacle, 0.10, result.angular_z, 0.45, 0.45, 0.36,
        0.20, 4.0,
    )


def test_narrow_corridor_refuses_unsafe_obstacle_detour():
    command = FollowCommand(0.10, 0.0, True, 'tracking_metric_corridor')
    obstacle = np.array([[0.8, 0.54, 0.4]], dtype=np.float32)

    result = avoid_obstacles(command, corridor(1.20), obstacle)

    assert result.linear_x == 0.0
    assert not result.safe


def test_clear_and_invalid_cloud_data():
    command = FollowCommand(0.10, 0.0, True, 'tracking_metric_corridor')
    clear = np.empty((0, 3), dtype=np.float32)
    invalid = np.array([[np.nan, 0.0, 0.4]], dtype=np.float32)

    assert avoid_obstacles(command, corridor(), clear).safe
    assert not avoid_obstacles(command, corridor(), invalid).safe
    assert not avoid_obstacles(command, corridor(), None).safe


def test_in_place_recovery_is_checked_against_lidar_sweep():
    command = FollowCommand(0.0, 0.35, True, 'terrain_rotation_recovery')
    clear = np.empty((0, 3), dtype=np.float32)
    obstacle = np.array([[0.48, 0.38, 0.4]], dtype=np.float32)

    assert avoid_obstacles(command, corridor(), clear).safe
    blocked = avoid_obstacles(command, corridor(), obstacle)
    assert not blocked.safe
    assert blocked.reason == 'lidar_obstacle_stop'


def test_distant_obstacles_cannot_enter_four_second_sweep():
    command = FollowCommand(0.10, 0.0, True, 'tracking_metric_corridor')
    distant_points = np.full((20000, 3), (5.0, 0.0, 0.4))

    assert avoid_obstacles(command, corridor(), distant_points) == command


def test_lidar_clock_domain_mismatch_is_rejected():
    now = 1_789_571_615_000_000_000

    assert lidar_stamp_is_fresh(now - 200_000_000, now, 0.5)
    assert not lidar_stamp_is_fresh(2_165_400_024_240, now, 0.5)
    assert not lidar_stamp_is_fresh(now + 1_000_000, now, 0.5)
    assert not lidar_stamp_is_fresh(0, now, 0.5)
    assert not lidar_stamp_is_fresh(now - 600_000_000, now, 0.5)


def test_robot_body_returns_are_removed_before_obstacle_checks():
    points = np.array([
        [0.12, 0.00, 0.62],
        [-0.30, 0.20, 0.35],
        [0.60, 0.00, 0.40],
        [0.10, 0.50, 0.40],
    ], dtype=np.float32)

    filtered = filter_robot_footprint_returns(
        points, footprint_front=0.45, footprint_rear=0.45,
        footprint_half_width=0.36,
    )

    assert np.allclose(filtered, points[2:])


def test_isolated_lidar_noise_is_removed_but_obstacle_cluster_remains():
    points = np.array([
        [0.80, 0.00, 0.40],
        [0.83, 0.02, 0.42],
        [0.78, -0.03, 0.39],
        [1.10, 0.20, 0.26],
    ], dtype=np.float32)

    filtered = filter_isolated_obstacle_returns(
        points, radius=0.15, minimum_neighbors=3
    )

    assert filtered.shape == (3, 3)
    assert np.allclose(filtered, points[:3])


def test_too_few_lidar_returns_do_not_form_an_obstacle():
    filtered = filter_isolated_obstacle_returns(
        np.array([[1.0, 0.0, 0.3]], dtype=np.float32),
        radius=0.15,
        minimum_neighbors=3,
    )

    assert filtered.shape == (0, 3)


def test_standoff_ignores_returns_behind_the_body_front():
    points = np.array([
        [0.12, 0.00, 0.62],
        [1.20, 0.00, 0.40],
    ], dtype=np.float32)

    clearance = forward_obstacle_clearance(
        points, corridor(), 0.45, 0.36, 0.20
    )

    assert math.isclose(clearance, 0.75, abs_tol=1e-5)


def test_two_meter_standoff_measures_from_body_front():
    lane = corridor()
    points = np.array([
        [2.60, 0.0, 0.4],
        [1.00, 0.90, 0.4],
        [0.0, -2.0, 0.4],
    ], dtype=np.float32)

    clearance = forward_obstacle_clearance(
        points, lane, 0.45, 0.36, 0.20, maximum_distance=2.20
    )

    assert math.isclose(clearance, 2.15, abs_tol=1e-5)
    assert clearance <= 2.0 + 0.10 + 0.10 * (0.50 + 0.50)
    assert math.isinf(forward_obstacle_clearance(
        np.array([[2.80, 0.0, 0.4]]), lane,
        0.45, 0.36, 0.20, maximum_distance=2.20,
    ))


def test_standoff_fails_closed_on_missing_corridor_or_bad_data():
    points = np.array([[2.60, 0.0, 0.4]], dtype=np.float32)

    assert forward_obstacle_clearance(
        points, None, 0.45, 0.36, 0.20
    ) == -math.inf
    assert forward_obstacle_clearance(
        np.array([[np.nan, 0.0, 0.4]]), corridor(),
        0.45, 0.36, 0.20,
    ) == -math.inf


def test_standoff_remains_latched_after_obstacle_disappears():
    assert not standoff_reached_or_latched(False, math.inf, 2.0, 0.20)
    assert standoff_reached_or_latched(False, 2.15, 2.0, 0.20)
    assert standoff_reached_or_latched(True, math.inf, 2.0, 0.20)
    assert not standoff_reached_or_latched(False, 0.0, 0.0, 0.20)


def test_physical_ribbon_launch_is_speed_limited_and_fail_closed():
    source = (
        Path(__file__).resolve().parents[1]
        / 'launch' / 'red_boundary_navigation.launch.py'
    ).read_text(encoding='utf-8')

    assert (
        "DeclareLaunchArgument('nominal_speed', default_value='0.10')"
        in source
    )
    assert (
        "'minimum_tracking_speed', default_value='0.10'"
        in source
    )
    assert "'use_lidar_guard', default_value='true'" in source
    assert "'require_estop_heartbeat', default_value='true'" in source
    assert "'max_forward_speed': 0.10" in source
    assert "'obstacle_standoff_distance': 2.0" in source
    assert (
        "DeclareLaunchArgument('motion_enabled', default_value='false')"
        in source
    )
