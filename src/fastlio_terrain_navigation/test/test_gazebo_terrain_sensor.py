import numpy as np

from fastlio_terrain_navigation.gazebo_terrain_sensor import (
    points_in_sensor_range,
)


def test_points_in_sensor_range_does_not_reveal_distant_terrain():
    points = np.array([
        [0.0, 0.0, 0.0],
        [3.0, 4.0, 0.2],
        [5.01, 0.0, 0.0],
        [-8.0, 1.0, 1.0],
    ])

    visible = points_in_sensor_range(points, 0.0, 0.0, 5.0)

    assert np.allclose(visible, points[:2])
