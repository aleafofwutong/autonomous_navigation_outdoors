from nav_msgs.msg import OccupancyGrid

from fastlio_terrain_navigation.terrain_explorer import safe_frontier_candidates


def make_grid(values, resolution=0.1):
    message = OccupancyGrid()
    message.info.width = len(values[0])
    message.info.height = len(values)
    message.info.resolution = resolution
    message.info.origin.position.x = -0.5
    message.info.origin.position.y = -0.5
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


def test_unknown_map_without_known_free_cells_has_no_goal():
    grid = make_grid([[-1] * 4 for _ in range(4)])

    assert safe_frontier_candidates(grid, 0.0, 0.0, 0.5) == []
