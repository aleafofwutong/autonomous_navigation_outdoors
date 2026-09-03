#!/usr/bin/env python3
"""Unit tests for occupancy-grid frontier extraction."""

import math
from pathlib import Path
import sys

from nav_msgs.msg import OccupancyGrid

SCRIPT_DIRECTORY = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPT_DIRECTORY))

from frontier_explorer import (  # noqa: E402
    FrontierCandidate,
    _frontier_clearance_cells,
    _inset_goal_cell,
    _map_cell,
    approach_yaw,
    candidate_has_obstacle_nearby,
    find_frontier_cells,
    frontier_candidates,
    point_has_obstacle_nearby,
    staging_candidate,
)


def _grid(width=8, height=6):
    message = OccupancyGrid()
    message.info.width = width
    message.info.height = height
    message.info.resolution = 0.1
    message.info.origin.orientation.w = 1.0
    message.data = [-1] * (width * height)
    return message


def test_frontier_cells_touch_only_free_space():
    grid = _grid()
    for y in range(3):
        for x in range(1, 7):
            grid.data[y * grid.info.width + x] = 0

    frontiers, adjacent_free = find_frontier_cells(
        grid.data, grid.info.width, grid.info.height
    )

    assert frontiers
    assert any(y == 3 for _, y in frontiers)
    assert all(y <= 3 for _, y in frontiers)
    assert all(adjacent_free[cell] for cell in frontiers)


def test_frontier_candidate_is_in_known_free_space():
    grid = _grid()
    for y in range(3):
        for x in range(1, 7):
            grid.data[y * grid.info.width + x] = 0

    candidates, _ = frontier_candidates(grid, min_cluster_size=3)

    assert candidates
    assert candidates[0].size >= 3
    candidate_index = (
        candidates[0].cell[1] * grid.info.width + candidates[0].cell[0]
    )
    assert grid.data[candidate_index] == 0


def test_obstacle_clearance_rejects_nearby_goal():
    grid = _grid()
    grid.data[2 * grid.info.width + 2] = 100
    assert candidate_has_obstacle_nearby(grid, (2, 3), 0.15)
    assert not candidate_has_obstacle_nearby(grid, (6, 5), 0.15)


def test_world_point_is_rechecked_against_latest_obstacles():
    grid = _grid()
    grid.data[2 * grid.info.width + 2] = 100

    point = (0.35, 0.35)
    assert _map_cell(grid, point) == (3, 3)
    assert point_has_obstacle_nearby(grid, point, 0.15)
    assert not point_has_obstacle_nearby(grid, (0.75, 0.55), 0.15)


def test_large_frontier_is_sampled_into_multiple_goals():
    grid = _grid(width=14, height=10)
    for y in range(2, 8):
        for x in range(2, 12):
            grid.data[y * grid.info.width + x] = 0

    candidates, _ = frontier_candidates(
        grid,
        min_cluster_size=3,
        max_candidates_per_cluster=4,
        goal_inset_m=0.0,
    )

    assert len(candidates) == 4
    assert len({candidate.cell for candidate in candidates}) == 4


def test_approach_yaw_points_from_robot_to_goal():
    assert math.isclose(approach_yaw((0.0, 0.0), (0.0, -1.0)), -math.pi / 2.0)
    assert math.isclose(approach_yaw((1.0, 1.0), (-1.0, 1.0)), math.pi)


def test_distant_frontier_is_staged_in_known_safe_space():
    grid = _grid(width=80, height=20)
    grid.data = [0] * (grid.info.width * grid.info.height)
    target = FrontierCandidate(7.05, 1.05, 100, (70, 10))
    frontier_cells = {(79, y) for y in range(grid.info.height)}

    staged = staging_candidate(
        grid,
        (0.55, 1.05),
        target,
        max_leg_m=2.5,
        obstacle_clearance_m=0.2,
        frontier_cells=frontier_cells,
        frontier_clearance_m=0.25,
    )

    assert staged is not None
    assert staged.cell != target.cell
    assert math.hypot(staged.x - 0.55, staged.y - 1.05) <= 2.5
    assert grid.data[staged.cell[1] * grid.info.width + staged.cell[0]] == 0
    assert staged.cell not in _frontier_clearance_cells(grid, frontier_cells, 0.25)


def test_goal_is_inset_until_obstacle_clearance_is_met():
    grid = _grid(width=20, height=12)
    for y in range(2, 9):
        for x in range(2, 18):
            grid.data[y * grid.info.width + x] = 0
    for x in range(2, 18):
        grid.data[9 * grid.info.width + x] = 100

    goal_cell = _inset_goal_cell(
        grid,
        {(10, 8)},
        max_inset_cells=8,
        free_threshold=50,
        obstacle_clearance_m=0.15,
        occupied_threshold=65,
    )

    assert goal_cell[1] <= 6
    assert not candidate_has_obstacle_nearby(grid, goal_cell, 0.15)


def test_goal_stays_clear_of_unknown_frontier():
    grid = _grid(width=40, height=20)
    for y in range(2, 18):
        for x in range(2, 38):
            grid.data[y * grid.info.width + x] = 0

    candidates, frontiers = frontier_candidates(
        grid,
        min_cluster_size=3,
        max_candidates_per_cluster=4,
        goal_inset_m=1.2,
        frontier_clearance_m=0.5,
    )

    too_close = _frontier_clearance_cells(grid, frontiers, 0.5)
    assert candidates
    assert all(candidate.cell not in too_close for candidate in candidates)


def test_narrow_known_area_does_not_relax_frontier_clearance():
    grid = _grid(width=12, height=12)
    for y in range(3, 9):
        for x in range(3, 9):
            grid.data[y * grid.info.width + x] = 0

    candidates, frontiers = frontier_candidates(
        grid,
        min_cluster_size=3,
        goal_inset_m=0.0,
        frontier_clearance_m=0.5,
    )

    # The known area is only 0.6 m wide, so no free cell can be 0.5 m from
    # every unknown frontier. Returning a near-frontier fallback would be
    # unsafe and is intentionally rejected.
    too_close = _frontier_clearance_cells(grid, frontiers, 0.5)
    assert not candidates
    assert not too_close.intersection({candidate.cell for candidate in candidates})
