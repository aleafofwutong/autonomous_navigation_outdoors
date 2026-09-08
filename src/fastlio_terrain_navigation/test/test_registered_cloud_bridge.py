import math

import numpy as np
import pytest
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformException

from fastlio_terrain_navigation.registered_cloud_bridge import (
    RegisteredCloudBridge,
    filter_planar_self_returns,
    transform_xyz,
)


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


def test_planar_self_filter_runs_in_lidar_frame():
    points = np.array([
        [0.42, 0.00, -0.50],
        [0.30, 0.45, -0.70],
        [0.61, 0.00, -0.70],
    ], dtype=np.float32)

    filtered = filter_planar_self_returns(points, 0.0, 0.0, 0.60)

    np.testing.assert_allclose(filtered, [[0.61, 0.0, -0.70]])


class LatestTransformBuffer:
    def __init__(self, latest_stamp):
        self.calls = []
        self.latest = TransformStamped()
        self.latest.header.stamp = latest_stamp

    def lookup_transform(self, target, source, stamp, timeout):
        self.calls.append((target, source, stamp, timeout))
        if len(self.calls) == 1:
            raise TransformException('no transform at cloud timestamp')
        return self.latest


def make_bridge(latest_stamp):
    bridge = object.__new__(RegisteredCloudBridge)
    bridge.target_frame = 'map'
    bridge.transform_timeout = 0.08
    bridge.latest_transform_tolerance = 0.03
    bridge.tf_buffer = LatestTransformBuffer(latest_stamp)
    return bridge


def test_transform_lookup_accepts_nearby_latest_pose():
    bridge = make_bridge(Time(sec=12, nanosec=20_000_000))

    transform = bridge._lookup_transform(
        'lidar_link', Time(sec=12, nanosec=34_000_000)
    )

    assert transform.header.stamp.nanosec == 20_000_000
    assert len(bridge.tf_buffer.calls) == 2


def test_transform_lookup_rejects_stale_latest_pose():
    bridge = make_bridge(Time(sec=11, nanosec=900_000_000))

    with pytest.raises(TransformException):
        bridge._lookup_transform(
            'lidar_link', Time(sec=12, nanosec=34_000_000)
        )

    assert len(bridge.tf_buffer.calls) == 2
