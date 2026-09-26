"""Pure helpers for adding observed ribbon boundaries to a terrain costmap."""

import math

import cv2
import numpy as np


def transform_planar_points(points, pose):
    """Transform body-frame xyz points into the map using planar x/y/yaw."""
    points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    x, y, yaw = (float(value) for value in pose)
    cosine, sine = np.cos(yaw), np.sin(yaw)
    result = points.copy()
    result[:, 0] = x + cosine * points[:, 0] - sine * points[:, 1]
    result[:, 1] = y + sine * points[:, 0] + cosine * points[:, 1]
    return result


def interpolate_planar_pose(samples, stamp_ns, maximum_time_error_s=0.10):
    """Return the odometry pose aligned to a sensor timestamp.

    Samples are ``(stamp_ns, x, y, yaw)`` tuples. Yaw interpolation follows
    the shortest angular distance so crossing +/-pi does not create a jump.
    """
    if stamp_ns <= 0 or not samples or maximum_time_error_s < 0.0:
        return None
    ordered = sorted(samples, key=lambda sample: int(sample[0]))
    stamps = np.asarray([int(sample[0]) for sample in ordered], dtype=np.int64)
    target = int(stamp_ns)
    index = int(np.searchsorted(stamps, target, side='left'))
    maximum_error_ns = int(round(float(maximum_time_error_s) * 1e9))

    if index < len(ordered) and int(stamps[index]) == target:
        return tuple(float(value) for value in ordered[index][1:4])
    if index == 0:
        nearest = ordered[0]
        if int(nearest[0]) - target > maximum_error_ns:
            return None
        return tuple(float(value) for value in nearest[1:4])
    if index == len(ordered):
        nearest = ordered[-1]
        if target - int(nearest[0]) > maximum_error_ns:
            return None
        return tuple(float(value) for value in nearest[1:4])

    before = ordered[index - 1]
    after = ordered[index]
    nearest_error = min(
        target - int(before[0]), int(after[0]) - target
    )
    if nearest_error > maximum_error_ns:
        return None
    duration = int(after[0]) - int(before[0])
    if duration <= 0:
        return tuple(float(value) for value in before[1:4])
    fraction = (target - int(before[0])) / float(duration)
    x = float(before[1]) + fraction * (
        float(after[1]) - float(before[1])
    )
    y = float(before[2]) + fraction * (
        float(after[2]) - float(before[2])
    )
    yaw_before = float(before[3])
    yaw_delta = math.atan2(
        math.sin(float(after[3]) - yaw_before),
        math.cos(float(after[3]) - yaw_before),
    )
    yaw = math.atan2(
        math.sin(yaw_before + fraction * yaw_delta),
        math.cos(yaw_before + fraction * yaw_delta),
    )
    return x, y, yaw


def fit_straight_track(
    points,
    maximum_residual_m=0.30,
    minimum_span_m=0.40,
    minimum_inlier_fraction=0.60,
):
    """Fit a robust straight metric segment or reject an unstable track.

    Monocular range from apparent tape width is noisy along the viewing ray.
    For a course made from straight tape segments, projecting inliers onto a
    total-least-squares line prevents that noise becoming a curved obstacle.
    """
    track = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    track = track[np.isfinite(track).all(axis=1)]
    if (
        track.shape[0] < 2
        or maximum_residual_m <= 0.0
        or minimum_span_m <= 0.0
    ):
        return np.empty((0, 3), dtype=np.float32)

    xy = track[:, :2]
    inliers = np.ones(track.shape[0], dtype=bool)
    for _ in range(3):
        selected = xy[inliers]
        if selected.shape[0] < 2:
            return np.empty((0, 3), dtype=np.float32)
        center = np.mean(selected, axis=0)
        _u, _s, axes = np.linalg.svd(selected - center, full_matrices=False)
        direction = axes[0]
        normal = np.array((-direction[1], direction[0]))
        residuals = np.abs((xy - center) @ normal)
        updated = residuals <= float(maximum_residual_m)
        if np.array_equal(updated, inliers):
            break
        inliers = updated

    required = max(
        2,
        int(math.ceil(
            track.shape[0] * float(minimum_inlier_fraction)
        )),
    )
    if np.count_nonzero(inliers) < required:
        return np.empty((0, 3), dtype=np.float32)
    selected = xy[inliers]
    center = np.mean(selected, axis=0)
    _u, _s, axes = np.linalg.svd(selected - center, full_matrices=False)
    direction = axes[0]
    if np.dot(direction, xy[-1] - xy[0]) < 0.0:
        direction = -direction
    along = (selected - center) @ direction
    start = float(np.min(along))
    end = float(np.max(along))
    if end - start < float(minimum_span_m):
        return np.empty((0, 3), dtype=np.float32)
    return np.asarray((
        (center[0] + start * direction[0],
         center[1] + start * direction[1], 0.0),
        (center[0] + end * direction[0],
         center[1] + end * direction[1], 0.0),
    ), dtype=np.float32)


def fuse_straight_track_clusters(
    clusters,
    tracks,
    maximum_angle_deg=20.0,
    maximum_offset_m=0.60,
    maximum_gap_m=1.50,
    fit_residual_m=0.60,
    maximum_points_per_cluster=400,
):
    """Merge repeated straight segments and return stable line models.

    ``clusters`` contains the endpoint observations retained for each physical
    tape. Parallel tape on opposite road edges remains separate because its
    perpendicular offset exceeds ``maximum_offset_m``.
    """
    result = [
        np.asarray(cluster, dtype=np.float32).reshape(-1, 3)
        for cluster in clusters
        if np.asarray(cluster).size
    ]
    maximum_angle = math.radians(max(float(maximum_angle_deg), 0.0))

    def geometry(segment):
        fitted = fit_straight_track(
            segment,
            maximum_residual_m=float(fit_residual_m),
            minimum_span_m=0.05,
            minimum_inlier_fraction=0.50,
        )
        if fitted.shape[0] < 2:
            return None
        start = fitted[0, :2].astype(np.float64)
        end = fitted[-1, :2].astype(np.float64)
        vector = end - start
        length = float(np.linalg.norm(vector))
        if length <= 1e-6:
            return None
        direction = vector / length
        return fitted, start, end, 0.5 * (start + end), direction

    for raw_track in tracks:
        candidate_geometry = geometry(raw_track)
        if candidate_geometry is None:
            continue
        candidate, candidate_start, candidate_end, candidate_mid, candidate_dir = (
            candidate_geometry
        )
        best_index = None
        best_score = None
        for index, cluster in enumerate(result):
            cluster_geometry = geometry(cluster)
            if cluster_geometry is None:
                continue
            model, model_start, model_end, model_mid, model_dir = (
                cluster_geometry
            )
            angle = math.acos(float(np.clip(
                abs(np.dot(candidate_dir, model_dir)), 0.0, 1.0
            )))
            if angle > maximum_angle:
                continue
            normal = np.array((-model_dir[1], model_dir[0]))
            offset = abs(float(np.dot(candidate_mid - model_mid, normal)))
            if offset > float(maximum_offset_m):
                continue
            model_along = np.sort(np.array((
                np.dot(model_start - model_mid, model_dir),
                np.dot(model_end - model_mid, model_dir),
            )))
            candidate_along = np.sort(np.array((
                np.dot(candidate_start - model_mid, model_dir),
                np.dot(candidate_end - model_mid, model_dir),
            )))
            gap = max(
                float(model_along[0] - candidate_along[1]),
                float(candidate_along[0] - model_along[1]),
                0.0,
            )
            if gap > float(maximum_gap_m):
                continue
            score = (
                angle / max(maximum_angle, 1e-6)
                + offset / max(float(maximum_offset_m), 1e-6)
                + gap / max(float(maximum_gap_m), 1e-6)
            )
            if best_score is None or score < best_score:
                best_index = index
                best_score = score
        if best_index is None:
            result.append(candidate)
        else:
            combined = np.vstack((result[best_index], candidate))
            maximum_points = max(4, int(maximum_points_per_cluster))
            result[best_index] = combined[-maximum_points:]

    models = []
    stable_clusters = []
    for cluster in result:
        model = fit_straight_track(
            cluster,
            maximum_residual_m=float(fit_residual_m),
            minimum_span_m=0.05,
            minimum_inlier_fraction=0.50,
        )
        if model.shape[0] >= 2:
            stable_clusters.append(cluster)
            models.append(model)
    return stable_clusters, models


def overlay_boundary_tracks(
    base_costs,
    tracks,
    resolution,
    origin_x,
    origin_y,
    thickness_m=0.08,
    lethal_cost=100,
):
    """Rasterize each continuous map-frame boundary track as lethal cells."""
    costs = np.asarray(base_costs, dtype=np.int16)
    if costs.ndim != 2 or resolution <= 0.0:
        raise ValueError('invalid occupancy grid')
    fused = costs.copy()
    thickness = max(1, int(np.ceil(float(thickness_m) / resolution)))
    height, width = fused.shape
    for raw_track in tracks:
        track = np.asarray(raw_track, dtype=np.float32).reshape(-1, 3)
        track = track[np.isfinite(track).all(axis=1)]
        if track.shape[0] < 2:
            continue
        columns = np.floor(
            (track[:, 0] - float(origin_x)) / resolution
        ).astype(np.int32)
        rows = np.floor(
            (track[:, 1] - float(origin_y)) / resolution
        ).astype(np.int32)
        pixels = np.column_stack((columns, rows)).reshape(-1, 1, 2)
        canvas = np.zeros((height, width), dtype=np.uint8)
        cv2.polylines(
            canvas, [pixels], False, 255, thickness, cv2.LINE_8
        )
        fused[canvas != 0] = int(lethal_cost)
    return fused
