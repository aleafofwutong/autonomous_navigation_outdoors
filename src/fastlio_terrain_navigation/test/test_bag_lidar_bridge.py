import math

import numpy as np

from fastlio_terrain_navigation.bag_lidar_bridge import (
    register_sensor_points,
)


def test_register_sensor_points_applies_both_transforms():
    result = register_sensor_points(
        np.array([[1.0, 0.0, 0.25]], dtype=np.float32),
        (0.25, 0.0, 0.0),
        (0.0, 0.0, math.sin(math.pi / 2), math.cos(math.pi / 2)),
        (2.0, 3.0, 0.5),
        (0.0, 0.0, 0.0, 1.0),
    )

    np.testing.assert_allclose(result, [[1.25, 3.0, 0.75]], atol=1e-6)
