import math

import numpy as np

from fastlio_terrain_navigation.gazebo_motion_bridge import terrain_pose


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
