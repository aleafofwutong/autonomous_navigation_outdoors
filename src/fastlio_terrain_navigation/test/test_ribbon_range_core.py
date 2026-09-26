import cv2
import numpy as np

from fastlio_terrain_navigation.ribbon_range_core import (
    depth_ribbon_tracks,
    sparse_stereo_ribbon_tracks,
    split_left_right_tracks,
)


def _project(points, intrinsics):
    fx, fy, cx, cy = intrinsics
    return np.column_stack((
        fx * points[:, 0] / points[:, 2] + cx,
        fy * points[:, 1] / points[:, 2] + cy,
    ))


def _synthetic_tracks():
    ranges = np.linspace(1.0, 3.0, 80)
    return [
        np.column_stack((
            np.full_like(ranges, lateral),
            -0.10 * np.ones_like(ranges),
            ranges,
        ))
        for lateral in (-0.32, 0.32)
    ]


def _draw_tracks(image, mask, tracks, intrinsics, color=(0, 0, 255)):
    for track in tracks:
        pixels = np.rint(_project(track, intrinsics)).astype(np.int32)
        cv2.polylines(mask, [pixels], False, 255, 5, cv2.LINE_AA)
        cv2.polylines(image, [pixels], False, color, 5, cv2.LINE_AA)


def test_vertical_baseline_stereo_triangulates_ribbon_tracks():
    shape = (240, 320)
    intrinsics = (250.0, 250.0, 160.0, 120.0)
    primary_tracks = _synthetic_tracks()
    translation = np.asarray((0.0, -0.05, 0.0))
    secondary_tracks = [track - translation for track in primary_tracks]
    primary_image = np.zeros((*shape, 3), dtype=np.uint8)
    secondary_image = np.zeros((*shape, 3), dtype=np.uint8)
    primary_mask = np.zeros(shape, dtype=np.uint8)
    secondary_mask = np.zeros(shape, dtype=np.uint8)
    _draw_tracks(primary_image, primary_mask, primary_tracks, intrinsics)
    _draw_tracks(
        secondary_image, secondary_mask, secondary_tracks, intrinsics
    )

    tracks, diagnostics = sparse_stereo_ribbon_tracks(
        primary_image,
        primary_mask,
        secondary_image,
        secondary_mask,
        intrinsics,
        intrinsics,
        np.eye(3),
        translation,
        sample_spacing_px=8.0,
        epipolar_tolerance_px=2.5,
        maximum_reprojection_error_px=2.0,
        minimum_ray_angle_deg=0.10,
        minimum_points_per_track=4,
        minimum_match_fraction=0.20,
    )

    assert len(tracks) == 2
    assert diagnostics.confidence >= 0.20
    assert all(np.all(track[:, 2] > 0.0) for track in tracks)
    assert 1.0 <= np.median(np.concatenate(tracks)[:, 2]) <= 3.0


def test_depth_reprojection_ranges_primary_ribbon_pixels():
    shape = (240, 320)
    intrinsics = (250.0, 250.0, 160.0, 120.0)
    primary_tracks = _synthetic_tracks()
    translation = np.asarray((0.0, -0.05, 0.0))
    depth_tracks = [track - translation for track in primary_tracks]
    primary_mask = np.zeros(shape, dtype=np.uint8)
    dummy = np.zeros((*shape, 3), dtype=np.uint8)
    _draw_tracks(dummy, primary_mask, primary_tracks, intrinsics)
    depth = np.zeros(shape, dtype=np.uint16)
    for track in depth_tracks:
        pixels = np.rint(_project(track, intrinsics)).astype(np.int32)
        for pixel, point in zip(pixels, track):
            cv2.circle(
                depth,
                tuple(pixel),
                4,
                int(round(point[2] * 1000.0)),
                -1,
            )

    tracks, diagnostics, registered = depth_ribbon_tracks(
        primary_mask,
        depth,
        intrinsics,
        intrinsics,
        np.eye(3),
        translation,
        depth_scale=0.001,
        sample_spacing_px=8.0,
        association_radius_px=5,
        minimum_points_per_track=4,
        minimum_match_fraction=0.20,
    )

    assert len(tracks) == 2
    assert diagnostics.confidence >= 0.20
    assert np.count_nonzero(np.isfinite(registered)) > 0
    assert 1.0 <= np.median(np.concatenate(tracks)[:, 2]) <= 3.0


def test_left_right_track_selection_uses_base_flu_lateral_axis():
    forward = np.linspace(0.5, 3.0, 8)
    right = np.column_stack((forward, -0.8 * np.ones(8), np.zeros(8)))
    center = np.column_stack((forward, 0.0 * np.ones(8), np.zeros(8)))
    left = np.column_stack((forward, 0.9 * np.ones(8), np.zeros(8)))

    selected_left, selected_right = split_left_right_tracks(
        [center, right, left]
    )

    assert np.isclose(np.median(selected_left[:, 1]), 0.9)
    assert np.isclose(np.median(selected_right[:, 1]), -0.8)
