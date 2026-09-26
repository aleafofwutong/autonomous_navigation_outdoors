import numpy as np

from fastlio_terrain_navigation.ribbon_costmap_core import (
    fit_straight_track,
    fuse_straight_track_clusters,
    interpolate_planar_pose,
    overlay_boundary_tracks,
    transform_planar_points,
)


def test_planar_transform_uses_map_pose():
    points = np.array(((1.0, 0.0, 0.0), (2.0, 0.5, 0.0)))
    transformed = transform_planar_points(points, (3.0, 4.0, np.pi / 2.0))

    assert np.allclose(transformed[0], (3.0, 5.0, 0.0))
    assert np.allclose(transformed[1], (2.5, 6.0, 0.0))


def test_pose_interpolation_uses_sensor_timestamp_and_wraps_yaw():
    samples = (
        (1_000_000_000, 1.0, 2.0, np.deg2rad(179.0)),
        (1_100_000_000, 2.0, 4.0, np.deg2rad(-179.0)),
    )

    pose = interpolate_planar_pose(samples, 1_050_000_000, 0.06)

    assert np.allclose(pose[:2], (1.5, 3.0))
    assert np.isclose(abs(pose[2]), np.pi)


def test_pose_interpolation_rejects_unaligned_sensor_timestamp():
    samples = ((1_000_000_000, 1.0, 2.0, 0.0),)

    assert interpolate_planar_pose(samples, 1_250_000_000, 0.10) is None


def test_noisy_width_ranged_track_is_regularized_to_straight_segment():
    track = np.array((
        (0.4, -0.8, 0.0),
        (0.7, -0.4, 0.0),
        (0.9, 0.0, 0.0),
        (0.7, 0.4, 0.0),
        (0.4, 0.8, 0.0),
    ))

    fitted = fit_straight_track(
        track, maximum_residual_m=0.35, minimum_span_m=0.8
    )

    assert fitted.shape == (2, 3)
    assert np.allclose(fitted[:, 0], fitted[0, 0], atol=1e-6)
    assert np.ptp(fitted[:, 1]) > 1.4


def test_unstable_semantic_track_is_rejected():
    track = np.array((
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (1.0, 1.0, 0.0),
    ))

    fitted = fit_straight_track(
        track,
        maximum_residual_m=0.10,
        minimum_span_m=0.40,
        minimum_inlier_fraction=0.75,
    )

    assert fitted.shape == (0, 3)


def test_repeated_noisy_segments_fuse_to_one_straight_model():
    clusters = []
    for offset, angle in (
        (-0.12, -0.10), (0.10, 0.08), (-0.04, 0.03), (0.05, -0.04)
    ):
        direction = np.array((np.cos(angle), np.sin(angle)))
        normal = np.array((-direction[1], direction[0]))
        midpoint = np.array((1.0, 0.5)) + offset * normal
        endpoints = np.array((
            (*tuple(midpoint - direction), 0.0),
            (*tuple(midpoint + direction), 0.0),
        ))
        clusters, models = fuse_straight_track_clusters(
            clusters, (endpoints,)
        )

    assert len(clusters) == 1
    assert len(models) == 1
    assert models[0].shape == (2, 3)
    assert abs(models[0][1, 1] - models[0][0, 1]) < 0.12


def test_parallel_road_edges_remain_separate_clusters():
    left = np.array(((0.0, 1.0, 0.0), (3.0, 1.0, 0.0)))
    right = np.array(((0.0, -1.0, 0.0), (3.0, -1.0, 0.0)))

    clusters, models = fuse_straight_track_clusters([], (left, right))

    assert len(clusters) == 2
    assert len(models) == 2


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
