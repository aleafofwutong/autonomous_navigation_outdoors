import numpy as np

from fastlio_terrain_navigation.ribbon_costmap_core import (
    overlay_boundary_tracks,
    transform_planar_points,
)


def test_planar_transform_uses_map_pose():
    points = np.array(((1.0, 0.0, 0.0), (2.0, 0.5, 0.0)))
    transformed = transform_planar_points(points, (3.0, 4.0, np.pi / 2.0))

    assert np.allclose(transformed[0], (3.0, 5.0, 0.0))
    assert np.allclose(transformed[1], (2.5, 6.0, 0.0))


def test_boundary_tracks_become_continuous_lethal_costs():
    costs = np.zeros((20, 20), dtype=np.int16)
    left = np.array(((0.2, 0.5, 0.0), (1.7, 0.5, 0.0)))
    right = np.array(((0.2, 1.5, 0.0), (1.7, 1.5, 0.0)))

    fused = overlay_boundary_tracks(
        costs, (left, right), 0.1, 0.0, 0.0, thickness_m=0.08
    )

    assert np.all(fused[5, 2:18] == 100)
    assert np.all(fused[15, 2:18] == 100)
    assert fused[10, 10] == 0
    assert np.count_nonzero(costs) == 0


def test_unknown_and_terrain_costs_are_preserved_away_from_ribbon():
    costs = np.full((10, 10), -1, dtype=np.int16)
    costs[4, 4] = 72
    track = np.array(((0.1, 0.1, 0.0), (0.8, 0.1, 0.0)))

    fused = overlay_boundary_tracks(costs, (track,), 0.1, 0.0, 0.0)

    assert fused[4, 4] == 72
    assert fused[8, 8] == -1
    assert fused[1, 4] == 100
