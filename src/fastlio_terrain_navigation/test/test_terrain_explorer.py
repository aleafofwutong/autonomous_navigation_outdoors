import math
from types import SimpleNamespace

from nav_msgs.msg import OccupancyGrid

from fastlio_terrain_navigation.terrain_explorer import (
    TerrainExplorer,
    _map_cell,
    _map_point,
    known_cell_count,
    point_is_traversable,
    safe_frontier_candidates,
)


def make_grid(values, resolution=0.1):
    message = OccupancyGrid()
    message.info.width = len(values[0])
    message.info.height = len(values)
    message.info.resolution = resolution
    message.info.origin.position.x = -0.5
    message.info.origin.position.y = -0.5
    message.info.origin.orientation.w = 1.0
    message.data = [cell for row in values for cell in row]
    return message


def test_frontier_goal_is_staged_inside_known_area():
    values = [[-1] * 9 for _ in range(9)]
    for row in range(2, 7):
        for column in range(1, 6):
            values[row][column] = 0
    grid = make_grid(values)

    candidates = safe_frontier_candidates(
        grid, robot_x=-0.2, robot_y=0.0, clearance_m=0.2
    )

    assert candidates
    _gain, _distance, row, column = candidates[0]
    assert values[row][column] == 0
    assert column <= 5


def test_world_origin_boundary_maps_to_expected_cell():
    grid = make_grid([[0] * 11 for _ in range(11)])

    assert _map_cell(grid, 0.0, 0.0) == (5, 5)


def test_unknown_map_without_known_free_cells_has_no_goal():
    grid = make_grid([[-1] * 4 for _ in range(4)])

    assert safe_frontier_candidates(grid, 0.0, 0.0, 0.5) == []


def test_frontiers_on_disconnected_free_island_are_rejected():
    values = [[-1] * 15 for _ in range(9)]
    for row in range(2, 7):
        for column in range(1, 5):
            values[row][column] = 0
        for column in range(10, 14):
            values[row][column] = 0
    grid = make_grid(values)

    candidates = safe_frontier_candidates(
        grid,
        robot_x=-0.25,
        robot_y=0.0,
        clearance_m=0.1,
        obstacle_clearance_m=0.0,
    )

    assert candidates
    assert all(column < 5 for _score, _distance, _row, column in candidates)


def test_frontier_behind_footprint_sized_bottleneck_is_rejected():
    values = [[-1] * 25 for _ in range(15)]
    for row in range(2, 13):
        for column in range(1, 24):
            values[row][column] = 0
    for row in range(2, 13):
        if row != 7:
            values[row][12] = 100
    grid = make_grid(values)

    candidates = safe_frontier_candidates(
        grid,
        robot_x=0.05,
        robot_y=0.25,
        clearance_m=0.3,
        obstacle_clearance_m=0.0,
        path_clearance_m=0.2,
    )

    assert candidates
    assert all(column < 12 for _score, _distance, _row, column in candidates)


def test_robot_inside_boundary_margin_can_retreat_to_safe_component():
    values = [[-1] * 21 for _ in range(21)]
    for row in range(2, 19):
        for column in range(2, 19):
            values[row][column] = 0
    grid = make_grid(values)
    robot_x, robot_y = _map_point(grid, 10, 2)

    candidates = safe_frontier_candidates(
        grid,
        robot_x=robot_x,
        robot_y=robot_y,
        clearance_m=0.3,
        obstacle_clearance_m=0.0,
        path_clearance_m=0.2,
    )

    assert candidates
    assert all(values[row][column] == 0 for _, _, row, column in candidates)


def test_frontier_exclusion_prevents_immediate_retry():
    values = [[-1] * 15 for _ in range(15)]
    for row in range(3, 12):
        for column in range(3, 12):
            values[row][column] = 0
    grid = make_grid(values)
    candidates = safe_frontier_candidates(
        grid, 0.25, 0.25, 0.2, obstacle_clearance_m=0.0
    )
    assert candidates
    _score, _distance, row, column = candidates[0]
    x, y = _map_point(grid, row, column)

    filtered = safe_frontier_candidates(
        grid,
        0.25,
        0.25,
        0.2,
        obstacle_clearance_m=0.0,
        excluded_points=[(x, y, 10.0)],
    )

    assert filtered == []


def test_obstacle_clearance_and_active_goal_recheck():
    values = [[-1] * 15 for _ in range(15)]
    for row in range(2, 13):
        for column in range(2, 13):
            values[row][column] = 0
    values[7][7] = 100
    grid = make_grid(values)

    candidates = safe_frontier_candidates(
        grid,
        0.0,
        0.0,
        clearance_m=0.1,
        obstacle_clearance_m=0.2,
    )

    assert candidates
    for _score, _distance, row, column in candidates:
        assert (row - 7) ** 2 + (column - 7) ** 2 > 4
    obstacle_x, obstacle_y = _map_point(grid, 7, 7)
    assert not point_is_traversable(
        grid, obstacle_x, obstacle_y, max_cost=70,
        obstacle_clearance_m=0.2,
    )


def test_known_cell_count_includes_obstacles_but_not_unknown():
    grid = make_grid([[0, 100, -1], [-1, 25, -1]])

    assert known_cell_count(grid) == 3


def test_heading_penalty_prefers_front_facing_frontier():
    values = [[-1] * 15 for _ in range(15)]
    for row in range(3, 12):
        for column in range(3, 12):
            values[row][column] = 0
    grid = make_grid(values)

    candidates = safe_frontier_candidates(
        grid,
        robot_x=0.25,
        robot_y=0.25,
        clearance_m=0.2,
        obstacle_clearance_m=0.0,
        robot_yaw=0.0,
        heading_penalty=10.0,
    )

    assert candidates
    _score, _distance, row, column = candidates[0]
    x, y = _map_point(grid, row, column)
    assert x > 0.25
    assert abs(math.atan2(y - 0.25, x - 0.25)) < 0.2


def test_disabling_explorer_cancels_active_nav2_goal():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.enabled = True
    explorer.active_goal = object()
    explorer.cancel_pending = False
    canceled = []
    explorer._cancel_active_goal = canceled.append
    explorer._publish_status = lambda _status: None
    response = SimpleNamespace(success=False, message='')

    result = explorer._set_enabled_callback(
        SimpleNamespace(data=False), response)

    assert result.success is True
    assert result.message == 'disabled'
    assert explorer.enabled is False
    assert canceled == ['disabled']


def test_enabling_explorer_resets_completion_and_replans():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.enabled = False
    explorer.active_goal = None
    explorer.cancel_pending = False
    explorer.no_candidate_cycles = 3
    explorer.last_plan_time = 5.0
    explorer.grid = object()
    complete = []
    statuses = []
    explorer._set_complete = complete.append
    explorer._publish_status = statuses.append
    response = SimpleNamespace(success=False, message='')

    result = explorer._set_enabled_callback(
        SimpleNamespace(data=True), response)

    assert result.success is True
    assert result.message == 'enabled'
    assert explorer.enabled is True
    assert explorer.no_candidate_cycles == 0
    assert explorer.last_plan_time == 0.0
    assert complete == [False]
    assert statuses == ['enabled; planning']


def test_status_heartbeat_republishes_last_state():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.last_status = 'navigating_to_frontier'
    published = []
    explorer.status_pub = SimpleNamespace(
        publish=lambda message: published.append(message.data)
    )

    explorer._publish_status_heartbeat()

    assert published == ['navigating_to_frontier']


def test_bootstrap_scan_rotates_in_place_when_no_safe_frontier_exists():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.grid = make_grid([[0] * 11 for _ in range(11)])
    explorer.robot_x = 0.0
    explorer.robot_y = 0.0
    explorer.robot_yaw = 0.25
    explorer.bootstrap_scan_attempts = 0
    explorer.action_client = SimpleNamespace(server_is_ready=lambda: True)
    values = {
        'bootstrap_scan_enabled': True,
        'bootstrap_scan_max_turns': 4,
        'bootstrap_scan_yaw_step_rad': math.pi / 2.0,
        'max_cost': 70,
    }
    explorer.get_parameter = lambda name: SimpleNamespace(
        value=values[name]
    )
    sent = []
    explorer._send_goal = lambda *args, **kwargs: sent.append(
        (args, kwargs)
    )
    explorer._publish_status = lambda _status: None

    assert explorer._try_bootstrap_scan()
    assert explorer.bootstrap_scan_attempts == 1
    args, kwargs = sent[0]
    assert args == (0.0, 0.0, None)
    assert kwargs['goal_kind'] == 'bootstrap_scan'
    assert math.isclose(kwargs['yaw_override'], 0.25 + math.pi / 2.0)


def test_bootstrap_scan_stops_after_bounded_number_of_turns():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.bootstrap_scan_attempts = 4
    values = {
        'bootstrap_scan_enabled': True,
        'bootstrap_scan_max_turns': 4,
    }
    explorer.get_parameter = lambda name: SimpleNamespace(
        value=values[name]
    )

    assert not explorer._try_bootstrap_scan()
