import math
from types import SimpleNamespace

from nav_msgs.msg import OccupancyGrid

from fastlio_terrain_navigation.terrain_explorer import (
    TerrainExplorer,
    _map_cell,
    _map_point,
    exclude_frontier_candidates,
    known_cell_count,
    point_is_traversable,
    safe_continuation_goal,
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


def test_frontier_rounding_cannot_conflict_with_path_erosion():
    values = [[-1] * 31 for _ in range(31)]
    for row in range(3, 28):
        for column in range(3, 28):
            values[row][column] = 0
    grid = make_grid(values)
    robot_x, robot_y = _map_point(grid, 15, 15)

    candidates = safe_frontier_candidates(
        grid,
        robot_x=robot_x,
        robot_y=robot_y,
        clearance_m=0.60,
        obstacle_clearance_m=0.0,
        path_clearance_m=0.55,
    )

    assert candidates
    for _score, _distance, row, column in candidates:
        distance_to_unknown = min(row - 2, column - 2, 28 - row, 28 - column)
        assert distance_to_unknown == 7


def test_course_clearance_keeps_discretized_curve_reachable():
    values = [[100] * 100 for _ in range(100)]
    # A two-metre physical course can have about 1.3 m of observed free width
    # after ribbon inflation and edge uncertainty. Draw a bent centerline with
    # the same cell-level inside-corner constriction seen in the Gazebo map.
    centerline = [(45, column) for column in range(15, 50)]
    centerline.extend((row, 50) for row in range(45, 85))
    for center_row, center_column in centerline:
        for row in range(center_row - 6, center_row + 7):
            for column in range(center_column - 6, center_column + 7):
                values[row][column] = 0
    # Unknown cells beyond the explored outgoing end create the next frontier.
    for row in range(79, 100):
        for column in range(44, 57):
            values[row][column] = -1
    grid = make_grid(values)
    robot_x, robot_y = _map_point(grid, 45, 18)

    candidates = safe_frontier_candidates(
        grid,
        robot_x=robot_x,
        robot_y=robot_y,
        clearance_m=0.60,
        obstacle_clearance_m=0.55,
        path_clearance_m=0.45,
    )

    assert candidates
    assert any(row >= 72 for _score, _distance, row, _column in candidates)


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


def test_goal_history_exclusion_reuses_ranked_frontiers():
    grid = make_grid([[0] * 5 for _ in range(5)])
    candidates = [
        (10.0, -1.0, 1, 1),
        (8.0, -2.0, 3, 3),
    ]
    x, y = _map_point(grid, 1, 1)

    filtered = exclude_frontier_candidates(
        grid, candidates, [(x, y, 0.11)]
    )

    assert filtered == [candidates[1]]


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


def test_safe_continuation_goal_stays_on_observed_clear_segment():
    values = [[-1] * 31 for _ in range(21)]
    for row in range(6, 15):
        for column in range(3, 25):
            values[row][column] = 0
    grid = make_grid(values)
    robot_x, robot_y = _map_point(grid, 10, 10)

    goal = safe_continuation_goal(
        grid,
        robot_x,
        robot_y,
        robot_yaw=0.0,
        maximum_distance_m=1.4,
        minimum_distance_m=0.6,
        maximum_angle_rad=math.pi / 4.0,
        angle_step_rad=math.pi / 12.0,
        max_cost=70,
        clearance_m=0.2,
    )

    assert goal is not None
    assert math.isclose(goal[0] - robot_x, 1.4, abs_tol=1e-6)
    assert math.isclose(goal[1], robot_y, abs_tol=1e-6)


def test_safe_continuation_goal_rejects_blocked_segment():
    values = [[-1] * 21 for _ in range(21)]
    for row in range(8, 13):
        for column in range(4, 17):
            values[row][column] = 0
    for row in range(8, 13):
        values[row][12] = 100
    grid = make_grid(values)
    robot_x, robot_y = _map_point(grid, 10, 8)

    goal = safe_continuation_goal(
        grid,
        robot_x,
        robot_y,
        robot_yaw=0.0,
        maximum_distance_m=1.0,
        minimum_distance_m=0.8,
        maximum_angle_rad=0.0,
        angle_step_rad=math.pi / 12.0,
        max_cost=70,
        clearance_m=0.1,
    )

    assert goal is None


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


def test_centerline_weight_prefers_middle_of_narrow_frontier_corridor():
    values = [[100] * 31 for _ in range(21)]
    for row in range(2, 19):
        for column in range(1, 25):
            values[row][column] = 0
        for column in range(25, 31):
            values[row][column] = -1
    grid = make_grid(values)
    robot_x, robot_y = _map_point(grid, 10, 10)

    candidates = safe_frontier_candidates(
        grid,
        robot_x=robot_x,
        robot_y=robot_y,
        clearance_m=0.3,
        obstacle_clearance_m=0.0,
        centerline_weight=20.0,
        centerline_clearance_m=1.0,
    )

    assert candidates
    _score, _distance, row, column = candidates[0]
    assert abs(row - 10) <= 1
    assert column == 22


def test_backtrack_penalty_keeps_edge_following_direction():
    values = [[-1] * 21 for _ in range(21)]
    for row in range(3, 18):
        for column in range(3, 18):
            values[row][column] = 0
    grid = make_grid(values)
    robot_x, robot_y = _map_point(grid, 10, 10)

    candidates = safe_frontier_candidates(
        grid,
        robot_x=robot_x,
        robot_y=robot_y,
        clearance_m=0.2,
        obstacle_clearance_m=0.0,
        robot_yaw=0.0,
        backtrack_penalty=100.0,
        backtrack_angle_rad=math.pi / 2.0,
    )

    assert candidates
    _score, _distance, row, column = candidates[0]
    x, _y = _map_point(grid, row, column)
    assert x >= robot_x


def test_maximum_heading_error_rejects_rear_only_frontier():
    values = [[100] * 21 for _ in range(21)]
    for row in range(3, 18):
        for column in range(0, 5):
            values[row][column] = -1
        for column in range(5, 19):
            values[row][column] = 0
    grid = make_grid(values)
    robot_x, robot_y = _map_point(grid, 10, 15)

    candidates = safe_frontier_candidates(
        grid,
        robot_x=robot_x,
        robot_y=robot_y,
        clearance_m=0.2,
        obstacle_clearance_m=0.0,
        robot_yaw=0.0,
        maximum_frontier_heading_error_rad=2.094,
    )

    assert candidates == []


def test_maximum_heading_error_allows_right_angle_frontier():
    values = [[100] * 21 for _ in range(21)]
    for row in range(3, 15):
        for column in range(3, 18):
            values[row][column] = 0
    for row in range(15, 21):
        for column in range(3, 18):
            values[row][column] = -1
    grid = make_grid(values)
    robot_x, robot_y = _map_point(grid, 7, 10)

    candidates = safe_frontier_candidates(
        grid,
        robot_x=robot_x,
        robot_y=robot_y,
        clearance_m=0.2,
        obstacle_clearance_m=0.0,
        robot_yaw=0.0,
        maximum_frontier_heading_error_rad=2.094,
    )

    assert candidates
    assert all(
        _map_point(grid, row, column)[1] > robot_y
        for _score, _distance, row, column in candidates
    )


def test_driven_route_is_sampled_once_per_spacing_interval():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.active_goal = object()
    explorer.goal_kind = 'frontier'
    explorer.robot_x = 0.0
    explorer.robot_y = 0.0
    explorer.covered_route = []
    values = {
        'route_sample_spacing_m': 0.5,
        'max_route_history_points': 3,
    }
    explorer.get_parameter = lambda name: SimpleNamespace(
        value=values[name]
    )

    explorer._record_route_sample()
    explorer.robot_x = 0.2
    explorer._record_route_sample()
    explorer.robot_x = 0.6
    explorer._record_route_sample()
    explorer.robot_x = 1.2
    explorer._record_route_sample()
    explorer.robot_x = 1.8
    explorer._record_route_sample()

    assert explorer.covered_route == [(0.6, 0.0), (1.2, 0.0), (1.8, 0.0)]


def test_driven_route_excludes_repeated_frontier_goal():
    grid = make_grid([[0] * 5 for _ in range(5)])
    candidates = [
        (10.0, -2.0, 1, 1),
        (9.0, -3.0, 3, 3),
    ]
    first_x, first_y = _map_point(grid, 1, 1)

    filtered = exclude_frontier_candidates(
        grid, candidates, [(first_x, first_y, 0.2)]
    )

    assert filtered == [candidates[1]]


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
    explorer.visited_goals = [(1.0, 2.0)]
    explorer.covered_route = [(0.5, 0.0)]
    explorer.failed_goals = [(3.0, 4.0, 5.0)]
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
    assert explorer.visited_goals == []
    assert explorer.covered_route == []
    assert explorer.failed_goals == []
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


def test_costmap_cell_growth_does_not_toggle_completed_state():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.exploration_complete = True
    explorer.completion_known_cells = 4
    expanded = make_grid([[0, 0, 0], [0, 0, -1]])

    explorer._costmap_callback(expanded)

    assert explorer.grid is expanded
    assert explorer.exploration_complete is True


def test_bootstrap_scan_rotates_in_place_when_no_safe_frontier_exists():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.grid = make_grid([[0] * 11 for _ in range(11)])
    explorer.robot_x = 0.0
    explorer.robot_y = 0.0
    explorer.robot_yaw = 0.25
    explorer.bootstrap_scan_attempts = 0
    explorer.frontier_goal_attempted = False
    explorer.spin_action_client = SimpleNamespace(
        server_is_ready=lambda: True
    )
    values = {
        'bootstrap_scan_enabled': True,
        'bootstrap_scan_max_turns': 4,
        'bootstrap_scan_max_known_cells': 5000,
        'bootstrap_scan_yaw_step_rad': math.pi / 2.0,
        'max_cost': 70,
    }
    explorer.get_parameter = lambda name: SimpleNamespace(
        value=values[name]
    )
    sent = []
    explorer._send_spin_goal = sent.append
    explorer._publish_status = lambda _status: None

    assert explorer._try_bootstrap_scan()
    assert explorer.bootstrap_scan_attempts == 1
    assert len(sent) == 1
    assert math.isclose(sent[0], math.pi / 2.0)


def test_bootstrap_scan_waits_for_dedicated_spin_server():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.grid = make_grid([[0] * 11 for _ in range(11)])
    explorer.robot_x = 0.0
    explorer.robot_y = 0.0
    explorer.bootstrap_scan_attempts = 0
    explorer.frontier_goal_attempted = False
    explorer.spin_action_client = SimpleNamespace(
        server_is_ready=lambda: False
    )
    values = {
        'bootstrap_scan_enabled': True,
        'bootstrap_scan_max_turns': 4,
        'bootstrap_scan_max_known_cells': 5000,
        'max_cost': 70,
    }
    explorer.get_parameter = lambda name: SimpleNamespace(
        value=values[name]
    )
    statuses = []
    explorer._publish_status = statuses.append

    assert explorer._try_bootstrap_scan()
    assert explorer.bootstrap_scan_attempts == 0
    assert statuses == ['waiting_for_nav2_spin_action_server']


def test_bootstrap_scan_sends_relative_spin_with_server_allowance():
    class PendingGoal:
        def __init__(self):
            self.callbacks = []

        def add_done_callback(self, callback):
            self.callbacks.append(callback)

    class SpinClient:
        def __init__(self):
            self.goal = None
            self.feedback_callback = None
            self.pending = PendingGoal()

        def send_goal_async(self, goal, feedback_callback):
            self.goal = goal
            self.feedback_callback = feedback_callback
            return self.pending

    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.grid = make_grid([[0] * 11 for _ in range(11)])
    explorer.robot_x = 0.1
    explorer.robot_y = -0.2
    explorer.bootstrap_scan_attempts = 1
    explorer.goal_request_future = None
    explorer.spin_action_client = SpinClient()
    values = {
        'bootstrap_scan_time_allowance_s': 25.25,
        'bootstrap_scan_max_turns': 4,
    }
    explorer.get_parameter = lambda name: SimpleNamespace(
        value=values[name]
    )
    statuses = []
    explorer._publish_status = statuses.append

    explorer._send_spin_goal(math.pi / 2.0)

    goal = explorer.spin_action_client.goal
    assert math.isclose(goal.target_yaw, math.pi / 2.0)
    assert goal.time_allowance.sec == 25
    assert goal.time_allowance.nanosec == 250_000_000
    assert explorer.goal_target == (0.1, -0.2)
    assert explorer.goal_kind == 'bootstrap_scan'
    assert explorer.goal_request_future is explorer.spin_action_client.pending
    assert explorer.spin_action_client.pending.callbacks == [
        explorer._goal_response_callback
    ]
    assert statuses == ['bootstrap scan turn 1/4 by 1.57 rad']


def test_bootstrap_scan_stops_after_bounded_number_of_turns():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.bootstrap_scan_attempts = 4
    explorer.frontier_goal_attempted = False
    values = {
        'bootstrap_scan_enabled': True,
        'bootstrap_scan_max_turns': 4,
    }
    explorer.get_parameter = lambda name: SimpleNamespace(
        value=values[name]
    )

    assert not explorer._try_bootstrap_scan()


def test_bootstrap_scan_is_not_repeated_after_frontier_navigation():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.bootstrap_scan_attempts = 0
    explorer.frontier_goal_attempted = True
    explorer.get_parameter = lambda name: SimpleNamespace(
        value={'bootstrap_scan_enabled': True}[name]
    )

    assert not explorer._try_bootstrap_scan()


def test_bootstrap_scan_is_skipped_for_mature_map():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.grid = make_grid([[0] * 80 for _ in range(80)])
    explorer.bootstrap_scan_attempts = 0
    explorer.frontier_goal_attempted = False
    values = {
        'bootstrap_scan_enabled': True,
        'bootstrap_scan_max_turns': 4,
        'bootstrap_scan_max_known_cells': 5000,
    }
    explorer.get_parameter = lambda name: SimpleNamespace(
        value=values[name]
    )

    assert not explorer._try_bootstrap_scan()


def test_bootstrap_scan_is_not_canceled_by_frontier_clearance_check():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.cancel_pending = False
    explorer.goal_target = (0.0, 0.0)
    explorer.goal_kind = 'bootstrap_scan'
    explorer.goal_started = 0.0
    explorer.goal_unsafe_cycles = 0
    explorer.get_parameter = lambda name: SimpleNamespace(
        value={'bootstrap_scan_timeout_s': 30.0}[name]
    )
    canceled = []
    explorer._cancel_active_goal = canceled.append

    explorer._monitor_active_goal(now=10.0)

    assert canceled == []
    assert explorer.goal_unsafe_cycles == 0


def test_frontier_goal_requires_repeated_unsafe_observations(monkeypatch):
    monkeypatch.setattr(
        'fastlio_terrain_navigation.terrain_explorer.point_is_traversable',
        lambda *_args, **_kwargs: False,
    )
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.cancel_pending = False
    explorer.goal_target = (1.0, 2.0)
    explorer.goal_kind = 'frontier'
    explorer.goal_started = 0.0
    explorer.goal_unsafe_cycles = 0
    explorer.grid = object()
    values = {
        'goal_timeout_s': 120.0,
        'max_cost': 70,
        'obstacle_clearance_m': 0.35,
        'goal_unsafe_confirmations': 3,
    }
    explorer.get_parameter = lambda name: SimpleNamespace(
        value=values[name]
    )
    canceled = []
    explorer._cancel_active_goal = canceled.append

    explorer._monitor_active_goal(now=1.0)
    explorer._monitor_active_goal(now=2.0)
    assert canceled == []

    explorer._monitor_active_goal(now=3.0)

    assert canceled == ['frontier goal became unsafe']


def test_failed_frontier_waits_for_cooldown_without_counting_completion():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    values = {
        'minimum_known_cells': 4,
        'completion_confirmations': 2,
        'failed_goal_cooldown_s': 45.0,
        'minimum_completion_route_length_m': 0.0,
    }
    explorer.grid = make_grid([
        [0, 0, 0],
        [0, 0, -1],
        [0, 0, 0],
    ])
    explorer.failed_goals = [(0.0, 0.0, 10.0)]
    explorer.covered_route = []
    explorer.no_candidate_cycles = 1
    explorer.no_candidate_known_cells = None
    explorer.get_parameter = lambda name: SimpleNamespace(
        value=values[name]
    )
    explorer._try_bootstrap_scan = lambda: False
    statuses = []
    completed = []
    explorer._publish_status = statuses.append
    explorer._set_complete = completed.append

    explorer._handle_no_candidates('failed', now=20.0)

    assert explorer.no_candidate_cycles == 0
    assert explorer.no_candidate_known_cells == 8
    assert completed == []
    assert statuses == [
        'reachable frontier cooling down after failure (35 s)'
    ]


def test_exhausted_frontier_can_finish_a_minimum_length_course():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    values = {
        'minimum_known_cells': 4,
        'completion_confirmations': 2,
        'completion_map_stability_cells': 2,
        'failed_goal_cooldown_s': 45.0,
        'minimum_completion_route_length_m': 5.0,
    }
    explorer.grid = make_grid([
        [0, 0, 0],
        [0, 0, -1],
        [0, 0, 0],
    ])
    explorer.failed_goals = [(0.0, 0.0, 10.0)]
    explorer.covered_route = [(0.0, 0.0), (5.0, 0.0)]
    explorer.no_candidate_cycles = 0
    explorer.no_candidate_known_cells = None
    explorer.get_parameter = lambda name: SimpleNamespace(
        value=values[name]
    )
    explorer._try_bootstrap_scan = lambda: False
    statuses = []
    completed = []
    explorer._publish_status = statuses.append
    explorer._set_complete = completed.append

    explorer._handle_no_candidates('failed', now=20.0)
    explorer._handle_no_candidates('failed', now=21.0)
    explorer._handle_no_candidates('failed', now=22.0)

    assert explorer.no_candidate_cycles == 2
    assert completed == [True]
    assert statuses[-2] == (
        'course complete; remaining frontier exhausted (2/2)'
    )
    assert statuses[-1] == 'exploration complete: 8 terrain cells observed'


def test_failed_frontier_exclusion_expires_after_cooldown():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    explorer.failed_goals = [(1.0, 2.0, 10.0)]
    values = {
        'failed_goal_radius_m': 1.75,
        'failed_goal_cooldown_s': 45.0,
    }
    explorer.get_parameter = lambda name: SimpleNamespace(
        value=values[name]
    )

    assert explorer._failed_exclusions(20.0) == [(1.0, 2.0, 1.75)]
    assert explorer._failed_exclusions(55.0) == []


def test_only_visited_frontiers_contribute_to_completion_confirmation():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    values = {
        'minimum_known_cells': 4,
        'completion_confirmations': 2,
        'completion_map_stability_cells': 2,
        'minimum_completion_route_length_m': 0.0,
    }
    explorer.grid = make_grid([
        [0, 0, 0],
        [0, 0, -1],
        [0, 0, 0],
    ])
    explorer.no_candidate_cycles = 0
    explorer.no_candidate_known_cells = None
    explorer.covered_route = []
    explorer.get_parameter = lambda name: SimpleNamespace(
        value=values[name]
    )
    explorer._try_bootstrap_scan = lambda: False
    statuses = []
    completed = []
    explorer._publish_status = statuses.append
    explorer._set_complete = completed.append

    explorer._handle_no_candidates('visited', now=20.0)
    explorer._handle_no_candidates('visited', now=21.0)
    explorer._handle_no_candidates('visited', now=22.0)

    assert explorer.no_candidate_cycles == 2
    assert explorer.completion_known_cells == 8
    assert completed == [True]
    assert statuses[-2] == 'no unvisited reachable frontier (2/2)'
    assert statuses[-1] == 'exploration complete: 8 terrain cells observed'


def test_map_growth_resets_completion_confirmation():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    values = {
        'minimum_known_cells': 4,
        'completion_confirmations': 2,
        'completion_map_stability_cells': 2,
        'minimum_completion_route_length_m': 0.0,
    }
    explorer.grid = make_grid([
        [0, 0, 0],
        [0, 0, -1],
        [0, 0, 0],
    ])
    explorer.no_candidate_cycles = 1
    explorer.no_candidate_known_cells = 5
    explorer.covered_route = []
    explorer.get_parameter = lambda name: SimpleNamespace(
        value=values[name]
    )
    explorer._try_bootstrap_scan = lambda: False
    statuses = []
    explorer._publish_status = statuses.append
    explorer._set_complete = lambda _complete: None

    explorer._handle_no_candidates('none', now=20.0)

    assert explorer.no_candidate_cycles == 0
    assert explorer.no_candidate_known_cells == 8
    assert statuses == [
        'terrain map still updating (+3 cells); replanning'
    ]


def test_minimum_route_length_prevents_transient_completion():
    explorer = TerrainExplorer.__new__(TerrainExplorer)
    values = {
        'minimum_known_cells': 4,
        'completion_confirmations': 2,
        'completion_map_stability_cells': 2,
        'minimum_completion_route_length_m': 5.0,
        'continuation_goal_enabled': False,
    }
    explorer.grid = make_grid([
        [0, 0, 0],
        [0, 0, -1],
        [0, 0, 0],
    ])
    explorer.covered_route = [(0.0, 0.0), (2.0, 0.0)]
    explorer.no_candidate_cycles = 1
    explorer.no_candidate_known_cells = 8
    explorer.get_parameter = lambda name: SimpleNamespace(
        value=values[name]
    )
    explorer._try_bootstrap_scan = lambda: False
    statuses = []
    completed = []
    explorer._publish_status = statuses.append
    explorer._set_complete = completed.append

    explorer._handle_no_candidates('none', now=20.0)

    assert explorer.no_candidate_cycles == 0
    assert completed == []
    assert statuses == [
        'waiting for additional reachable frontier (route 2.0/5.0 m)'
    ]
