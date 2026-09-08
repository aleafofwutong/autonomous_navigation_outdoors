from collections import deque

import numpy as np

from fastlio_terrain_navigation.terrain_mapper import pose_sample_for_stamp


def pose_sample(stamp_ns, x):
    return (
        stamp_ns,
        np.array([x, 0.0, 0.0], dtype=np.float32),
        np.eye(3, dtype=np.float32),
    )


def test_cloud_uses_nearest_historical_pose_instead_of_latest_pose():
    history = deque([
        pose_sample(1_000_000_000, 1.0),
        pose_sample(1_100_000_000, 1.1),
        pose_sample(1_200_000_000, 1.2),
    ])

    position, rotation = pose_sample_for_stamp(
        history, 1_105_000_000, 20_000_000
    )

    np.testing.assert_allclose(position, [1.1, 0.0, 0.0])
    np.testing.assert_array_equal(rotation, np.eye(3, dtype=np.float32))


def test_cloud_without_pose_inside_tolerance_is_rejected():
    history = deque([pose_sample(1_000_000_000, 1.0)])

    assert pose_sample_for_stamp(
        history, 1_250_000_000, 200_000_000
    ) is None


def test_unstamped_cloud_uses_latest_pose():
    history = deque([
        pose_sample(1_000_000_000, 1.0),
        pose_sample(1_100_000_000, 1.1),
    ])

    position, _rotation = pose_sample_for_stamp(history, 0, 0)

    np.testing.assert_allclose(position, [1.1, 0.0, 0.0])
