import math

import numpy as np

from fastlio_terrain_navigation.bag_lidar_bridge import (
    interpolate_6dof_pose,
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


def pose_sample(stamp_ns, translation, rotation):
    return stamp_ns, translation, rotation


def test_pose_interpolation_uses_midpoint_translation():
    pose = interpolate_6dof_pose([
        pose_sample(1_000_000_000, (0.0, 1.0, 2.0), (0.0, 0.0, 0.0, 1.0)),
        pose_sample(1_200_000_000, (2.0, 3.0, 4.0), (0.0, 0.0, 0.0, 1.0)),
    ], 1_100_000_000, maximum_time_error_s=0.10)

    assert pose is not None
    np.testing.assert_allclose(pose[0], [1.0, 2.0, 3.0], atol=1e-9)


def test_pose_interpolation_slerps_rotation():
    pose = interpolate_6dof_pose([
        pose_sample(1_000_000_000, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
        pose_sample(1_200_000_000, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0)),
    ], 1_100_000_000, maximum_time_error_s=0.10)

    assert pose is not None
    expected = [0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)]
    np.testing.assert_allclose(pose[1], expected, atol=1e-9)


def test_pose_interpolation_handles_quaternion_sign_flip():
    pose = interpolate_6dof_pose([
        pose_sample(1_000_000_000, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
        pose_sample(1_100_000_000, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, -1.0)),
    ], 1_050_000_000, maximum_time_error_s=0.10)

    assert pose is not None
    np.testing.assert_allclose(pose[1], [0.0, 0.0, 0.0, 1.0], atol=1e-9)


def test_pose_interpolation_rejects_stamp_outside_tolerance():
    pose = interpolate_6dof_pose([
        pose_sample(1_000_000_000, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
    ], 1_110_000_000, maximum_time_error_s=0.10)

    assert pose is None


def test_pose_interpolation_rejects_zero_sensor_stamp():
    pose = interpolate_6dof_pose([
        pose_sample(
            1_000_000_000,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0, 1.0),
        ),
    ], 0, maximum_time_error_s=0.10)

    assert pose is None


def test_pose_interpolation_returns_exact_normalized_sample():
    pose = interpolate_6dof_pose([
        pose_sample(1_000_000_000, (1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 2.0)),
    ], 1_000_000_000, maximum_time_error_s=0.0)

    assert pose is not None
    np.testing.assert_allclose(pose[0], [1.0, 2.0, 3.0], atol=1e-9)
    np.testing.assert_allclose(pose[1], [0.0, 0.0, 0.0, 1.0], atol=1e-9)
