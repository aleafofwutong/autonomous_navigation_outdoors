import math
import os

import numpy as np

from fastlio_terrain_navigation.gazebo_motion_bridge import (
    red_boundary_course_height,
    request_has_timed_out,
    terrain_pose,
)
from fastlio_terrain_navigation.launch_guard import (
    acquire_process_lock,
    parse_launch_boolean,
)


class PendingFuture:
    def __init__(self, done=False):
        self._done = done

    def done(self):
        return self._done


def test_terrain_pose_uses_3d_ramp_height_and_attitude():
    z, quaternion = terrain_pose(3.5, 0.0, 0.0)

    assert math.isclose(
        z, 1.5 * math.tan(math.radians(18.0)), rel_tol=1e-6
    )
    assert np.isclose(np.linalg.norm(quaternion), 1.0)
    assert quaternion[1] < 0.0


def test_terrain_pose_stays_level_on_flat_ground():
    z, quaternion = terrain_pose(-6.0, 0.0, 0.0)

    assert math.isclose(z, 0.0)
    assert np.allclose(quaternion, (0.0, 0.0, 0.0, 1.0))


def test_red_boundary_course_height_has_ramp_and_upper_platform():
    assert math.isclose(red_boundary_course_height(6.0, 8.0), 0.0)
    assert math.isclose(red_boundary_course_height(6.0, 11.0), 0.5)
    assert math.isclose(red_boundary_course_height(6.0, 13.0), 1.0)
    assert math.isclose(red_boundary_course_height(6.0, 18.0), 1.0)
    assert math.isclose(red_boundary_course_height(2.0, 11.0), 0.0)

    z, quaternion = terrain_pose(
        6.0,
        11.0,
        math.pi / 2.0,
        height_function=red_boundary_course_height,
    )
    assert math.isclose(z, 0.5)
    assert not np.allclose(quaternion, (0.0, 0.0, 0.0, 1.0))


def test_stale_gazebo_request_is_retried_after_wall_clock_timeout():
    pending = PendingFuture()

    assert not request_has_timed_out(pending, 10.0, 10.4, 0.5)
    assert request_has_timed_out(pending, 10.0, 10.6, 0.5)
    assert not request_has_timed_out(PendingFuture(done=True), 10.0, 20.0, 0.5)
    assert not request_has_timed_out(None, None, 20.0, 0.5)


def test_launch_boolean_validation_rejects_typographical_errors():
    assert parse_launch_boolean('true', 'exploration') is True
    assert parse_launch_boolean('0', 'exploration') is False

    try:
        parse_launch_boolean('ytue', 'exploration')
    except RuntimeError as error:
        assert 'exploration' in str(error)
        assert 'ytue' in str(error)
    else:
        raise AssertionError('invalid launch boolean was accepted')


def test_process_lock_is_reentrant_within_one_launch(tmp_path):
    name = 'test_pipeline_%d' % os.getpid()
    first = acquire_process_lock(name, tmp_path)
    second = acquire_process_lock(name, tmp_path)

    assert first is second
