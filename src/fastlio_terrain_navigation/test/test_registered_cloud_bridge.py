import math

import numpy as np

from fastlio_terrain_navigation.registered_cloud_bridge import transform_xyz


def test_transform_xyz_applies_rotation_then_translation():
    yaw = math.pi / 2.0
    transformed = transform_xyz(
        np.array([[1.0, 0.0, 0.5], [0.0, 2.0, -0.5]]),
        (3.0, -1.0, 2.0),
        (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)),
    )

    assert np.allclose(transformed, [
        [3.0, 0.0, 2.5],
        [1.0, -1.0, 1.5],
    ])


def test_transform_xyz_normalizes_quaternion():
    point = np.array([[0.25, -0.5, 1.0]])

    transformed = transform_xyz(
        point, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 4.0)
    )

    assert np.allclose(transformed, point)
