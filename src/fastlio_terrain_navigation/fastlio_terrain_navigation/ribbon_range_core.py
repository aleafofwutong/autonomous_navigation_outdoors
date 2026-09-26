"""Metric red-ribbon ranging with calibrated stereo or registered depth."""

from dataclasses import dataclass
import math
from typing import Sequence

import cv2
import numpy as np


@dataclass(frozen=True)
class RangeDiagnostics:
    sampled_pixels: int
    matched_pixels: int
    confidence: float
    primary_pixels: np.ndarray
    secondary_pixels: np.ndarray


def camera_matrix(intrinsics: Sequence[float]) -> np.ndarray:
    fx, fy, cx, cy = (float(value) for value in intrinsics[:4])
    if fx <= 0.0 or fy <= 0.0:
        raise ValueError('camera focal lengths must be positive')
    return np.asarray(
        ((fx, 0.0, cx), (0.0, fy, cy), (0.0, 0.0, 1.0)),
        dtype=np.float64,
    )


def quaternion_matrix_xyzw(quaternion: Sequence[float]) -> np.ndarray:
    x, y, z, w = (float(value) for value in quaternion)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12:
        raise ValueError('zero-length quaternion')
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.asarray((
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
         2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z),
         2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
         1.0 - 2.0 * (x * x + y * y)),
    ), dtype=np.float64)


def transform_tracks(
    tracks: list[np.ndarray],
    rotation: np.ndarray,
    translation: Sequence[float],
) -> list[np.ndarray]:
    """Transform standard optical XYZ tracks into another 3D frame."""
    rotation = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    translation = np.asarray(translation, dtype=np.float64).reshape(3)
    transformed = []
    for track in tracks:
        points = np.asarray(track, dtype=np.float64).reshape(-1, 3)
        if points.size:
            transformed.append(np.ascontiguousarray(
                points @ rotation.T + translation,
                dtype=np.float32,
            ))
    return transformed


def _component_centerlines(
    mask: np.ndarray,
    spacing_px: float,
    minimum_pixels: int = 24,
) -> list[np.ndarray]:
    """Sample the medial axis of each elongated binary component."""
    binary = np.asarray(mask > 0, dtype=np.uint8)
    if binary.ndim != 2:
        raise ValueError('expected a single-channel mask')
    count, labels, statistics, _ = cv2.connectedComponentsWithStats(
        binary, connectivity=8
    )
    tracks = []
    spacing = max(float(spacing_px), 1.0)
    for label in range(1, count):
        if int(statistics[label, cv2.CC_STAT_AREA]) < minimum_pixels:
            continue
        rows, columns = np.nonzero(labels == label)
        points = np.column_stack((columns, rows)).astype(np.float64)
        center = np.mean(points, axis=0)
        centered = points - center
        covariance = centered.T @ centered / max(points.shape[0] - 1, 1)
        eigenvalues, eigenvectors = np.linalg.eigh(covariance)
        major = eigenvectors[:, int(np.argmax(eigenvalues))]
        minor = np.asarray((-major[1], major[0]))
        longitudinal = centered @ major
        lateral = centered @ minor
        lower = float(np.percentile(longitudinal, 2.0))
        upper = float(np.percentile(longitudinal, 98.0))
        if upper - lower < 2.0 * spacing:
            continue
        samples = []
        for position in np.arange(lower, upper + 0.5 * spacing, spacing):
            selected = np.abs(longitudinal - position) <= 0.55 * spacing
            if np.count_nonzero(selected) < 2:
                continue
            point = (
                center
                + major * float(np.median(longitudinal[selected]))
                + minor * float(np.median(lateral[selected]))
            )
            samples.append(point)
        if len(samples) >= 2:
            tracks.append(np.ascontiguousarray(samples, dtype=np.float32))
    tracks.sort(key=lambda item: item.shape[0], reverse=True)
    return tracks


def _skew(vector: np.ndarray) -> np.ndarray:
    x, y, z = np.asarray(vector, dtype=np.float64).reshape(3)
    return np.asarray(((0.0, -z, y), (z, 0.0, -x), (-y, x, 0.0)))


def _patch_correlation(
    first: np.ndarray,
    second: np.ndarray,
    first_pixel: np.ndarray,
    second_pixel: np.ndarray,
    radius: int,
) -> float:
    size = 2 * max(int(radius), 1) + 1
    patch_a = cv2.getRectSubPix(
        first, (size, size), tuple(float(v) for v in first_pixel)
    ).astype(np.float32)
    patch_b = cv2.getRectSubPix(
        second, (size, size), tuple(float(v) for v in second_pixel)
    ).astype(np.float32)
    patch_a -= float(np.mean(patch_a))
    patch_b -= float(np.mean(patch_b))
    denominator = float(np.linalg.norm(patch_a) * np.linalg.norm(patch_b))
    if denominator <= 1e-5:
        return 0.0
    return float(np.clip(np.sum(patch_a * patch_b) / denominator, -1.0, 1.0))


def sparse_stereo_ribbon_tracks(
    primary_bgr: np.ndarray,
    primary_mask: np.ndarray,
    secondary_bgr: np.ndarray,
    secondary_mask: np.ndarray,
    primary_intrinsics: Sequence[float],
    secondary_intrinsics: Sequence[float],
    secondary_to_primary_rotation: np.ndarray,
    secondary_to_primary_translation: Sequence[float],
    sample_spacing_px: float = 12.0,
    epipolar_tolerance_px: float = 2.5,
    maximum_reprojection_error_px: float = 2.0,
    minimum_range_m: float = 0.30,
    maximum_range_m: float = 12.0,
    minimum_ray_angle_deg: float = 0.15,
    minimum_points_per_track: int = 4,
    minimum_match_fraction: float = 0.25,
    patch_radius: int = 4,
) -> tuple[list[np.ndarray], RangeDiagnostics]:
    """Triangulate ribbon centerline samples using calibrated epipolar search.

    The transform maps secondary optical coordinates into primary optical
    coordinates. This works for a vertical baseline; no horizontal-disparity
    assumption is made.
    """
    if primary_bgr.ndim != 3 or secondary_bgr.ndim != 3:
        raise ValueError('stereo inputs must be BGR images')
    k_primary = camera_matrix(primary_intrinsics)
    k_secondary = camera_matrix(secondary_intrinsics)
    rotation_sp = np.asarray(
        secondary_to_primary_rotation, dtype=np.float64
    ).reshape(3, 3)
    translation_sp = np.asarray(
        secondary_to_primary_translation, dtype=np.float64
    ).reshape(3)
    if np.linalg.norm(translation_sp) < 0.01:
        raise ValueError('stereo baseline is below 1 cm')

    # Projection of primary-frame points into the secondary camera.
    rotation_ps = rotation_sp.T
    translation_ps = -rotation_ps @ translation_sp
    projection_primary = k_primary @ np.column_stack((np.eye(3), np.zeros(3)))
    projection_secondary = k_secondary @ np.column_stack((
        rotation_ps, translation_ps
    ))
    fundamental = (
        np.linalg.inv(k_secondary).T
        @ _skew(translation_ps)
        @ rotation_ps
        @ np.linalg.inv(k_primary)
    )

    primary_tracks = _component_centerlines(
        primary_mask, sample_spacing_px
    )
    secondary_tracks = _component_centerlines(
        secondary_mask, max(2.0, 0.25 * sample_spacing_px)
    )
    secondary_pixels = (
        np.vstack(secondary_tracks)
        if secondary_tracks else np.empty((0, 2), dtype=np.float32)
    )
    gray_primary = cv2.cvtColor(primary_bgr, cv2.COLOR_BGR2GRAY)
    gray_secondary = cv2.cvtColor(secondary_bgr, cv2.COLOR_BGR2GRAY)
    output_tracks = []
    debug_primary = []
    debug_secondary = []
    sampled = sum(track.shape[0] for track in primary_tracks)

    for primary_track in primary_tracks:
        matches = []
        for order_index, primary_pixel in enumerate(primary_track):
            if secondary_pixels.shape[0] == 0:
                break
            line = fundamental @ np.asarray((
                primary_pixel[0], primary_pixel[1], 1.0
            ))
            denominator = math.hypot(float(line[0]), float(line[1]))
            if denominator <= 1e-9:
                continue
            distances = np.abs(
                secondary_pixels[:, 0] * line[0]
                + secondary_pixels[:, 1] * line[1]
                + line[2]
            ) / denominator
            candidate_indices = np.flatnonzero(
                distances <= float(epipolar_tolerance_px)
            )
            if candidate_indices.size == 0:
                continue
            if candidate_indices.size > 64:
                nearest = np.argsort(distances[candidate_indices])[:64]
                candidate_indices = candidate_indices[nearest]
            candidates = secondary_pixels[candidate_indices]
            first = np.repeat(
                np.asarray(primary_pixel, dtype=np.float64).reshape(2, 1),
                candidates.shape[0], axis=1,
            )
            homogeneous = cv2.triangulatePoints(
                projection_primary,
                projection_secondary,
                first,
                candidates.astype(np.float64).T,
            )
            valid_w = np.abs(homogeneous[3]) > 1e-9
            points = np.full((candidates.shape[0], 3), np.nan)
            points[valid_w] = (
                homogeneous[:3, valid_w] / homogeneous[3, valid_w]
            ).T
            secondary_xyz = points @ rotation_ps.T + translation_ps
            ranges = points[:, 2]
            valid = (
                np.isfinite(points).all(axis=1)
                & (points[:, 2] >= float(minimum_range_m))
                & (points[:, 2] <= float(maximum_range_m))
                & (secondary_xyz[:, 2] > 0.0)
            )
            primary_projection = points @ k_primary.T
            secondary_projection = secondary_xyz @ k_secondary.T
            with np.errstate(divide='ignore', invalid='ignore'):
                primary_projection = (
                    primary_projection[:, :2] / primary_projection[:, 2:3]
                )
                secondary_projection = (
                    secondary_projection[:, :2] / secondary_projection[:, 2:3]
                )
            reprojection = np.maximum(
                np.linalg.norm(primary_projection - primary_pixel, axis=1),
                np.linalg.norm(secondary_projection - candidates, axis=1),
            )
            primary_rays = points / np.maximum(
                np.linalg.norm(points, axis=1, keepdims=True), 1e-9
            )
            secondary_rays = points - translation_sp
            secondary_rays /= np.maximum(
                np.linalg.norm(secondary_rays, axis=1, keepdims=True), 1e-9
            )
            ray_angles = np.degrees(np.arccos(np.clip(
                np.sum(primary_rays * secondary_rays, axis=1), -1.0, 1.0
            )))
            valid &= (
                reprojection <= float(maximum_reprojection_error_px)
            ) & (ray_angles >= float(minimum_ray_angle_deg))
            if not np.any(valid):
                continue
            scores = np.full(candidates.shape[0], np.inf)
            for candidate_index in np.flatnonzero(valid):
                correlation = _patch_correlation(
                    gray_primary,
                    gray_secondary,
                    primary_pixel,
                    candidates[candidate_index],
                    patch_radius,
                )
                scores[candidate_index] = (
                    distances[candidate_indices[candidate_index]]
                    + reprojection[candidate_index]
                    + 0.75 * (1.0 - correlation)
                    + 0.01 * ranges[candidate_index]
                )
            best = int(np.argmin(scores))
            if not np.isfinite(scores[best]):
                continue
            matches.append((
                order_index,
                int(candidate_indices[best]),
                float(scores[best]),
                points[best],
                primary_pixel,
                candidates[best],
            ))

        # One secondary sample cannot validate several primary samples.
        matches.sort(key=lambda item: item[2])
        unique = []
        used_secondary = set()
        for match in matches:
            if match[1] in used_secondary:
                continue
            used_secondary.add(match[1])
            unique.append(match)
        unique.sort(key=lambda item: item[0])
        required = max(
            int(minimum_points_per_track),
            int(math.ceil(primary_track.shape[0] * minimum_match_fraction)),
        )
        if len(unique) < required:
            continue
        output_tracks.append(np.ascontiguousarray(
            [item[3] for item in unique], dtype=np.float32
        ))
        debug_primary.extend(item[4] for item in unique)
        debug_secondary.extend(item[5] for item in unique)

    matched = sum(track.shape[0] for track in output_tracks)
    confidence = matched / max(sampled, 1)
    diagnostics = RangeDiagnostics(
        sampled_pixels=sampled,
        matched_pixels=matched,
        confidence=float(np.clip(confidence, 0.0, 1.0)),
        primary_pixels=np.asarray(
            debug_primary, dtype=np.float32
        ).reshape(-1, 2),
        secondary_pixels=np.asarray(
            debug_secondary, dtype=np.float32
        ).reshape(-1, 2),
    )
    return output_tracks, diagnostics


def depth_ribbon_tracks(
    primary_mask: np.ndarray,
    depth_image: np.ndarray,
    primary_intrinsics: Sequence[float],
    depth_intrinsics: Sequence[float],
    depth_to_primary_rotation: np.ndarray,
    depth_to_primary_translation: Sequence[float],
    depth_scale: float = 0.001,
    sample_spacing_px: float = 12.0,
    depth_sampling_stride: int = 1,
    association_radius_px: int = 4,
    maximum_local_depth_spread_m: float = 0.30,
    minimum_range_m: float = 0.30,
    maximum_range_m: float = 12.0,
    minimum_points_per_track: int = 4,
    minimum_match_fraction: float = 0.25,
) -> tuple[list[np.ndarray], RangeDiagnostics, np.ndarray]:
    """Reproject a depth image into the primary image and range its ribbons."""
    k_primary = camera_matrix(primary_intrinsics)
    k_depth = camera_matrix(depth_intrinsics)
    rotation = np.asarray(
        depth_to_primary_rotation, dtype=np.float64
    ).reshape(3, 3)
    translation = np.asarray(
        depth_to_primary_translation, dtype=np.float64
    ).reshape(3)
    raw_depth = np.asarray(depth_image)
    if raw_depth.ndim != 2:
        raise ValueError('expected a single-channel depth image')
    if np.issubdtype(raw_depth.dtype, np.integer):
        depth_m = raw_depth.astype(np.float32) * float(depth_scale)
    else:
        depth_m = raw_depth.astype(np.float32)

    stride = max(1, int(depth_sampling_stride))
    rows, columns = np.mgrid[
        0:depth_m.shape[0]:stride, 0:depth_m.shape[1]:stride
    ]
    ranges = depth_m[::stride, ::stride]
    valid = (
        np.isfinite(ranges)
        & (ranges >= float(minimum_range_m))
        & (ranges <= float(maximum_range_m))
    )
    rows = rows[valid].astype(np.float64)
    columns = columns[valid].astype(np.float64)
    ranges = ranges[valid].astype(np.float64)
    primary_height, primary_width = np.asarray(primary_mask).shape
    registered = np.full(
        (primary_height, primary_width), np.nan, dtype=np.float32
    )
    if ranges.size:
        points_depth = np.column_stack((
            (columns - k_depth[0, 2]) * ranges / k_depth[0, 0],
            (rows - k_depth[1, 2]) * ranges / k_depth[1, 1],
            ranges,
        ))
        points_primary = points_depth @ rotation.T + translation
        valid_primary = (
            np.isfinite(points_primary).all(axis=1)
            & (points_primary[:, 2] >= float(minimum_range_m))
            & (points_primary[:, 2] <= float(maximum_range_m))
        )
        points_primary = points_primary[valid_primary]
        projected = points_primary @ k_primary.T
        projected = projected[:, :2] / projected[:, 2:3]
        pixel_columns = np.rint(projected[:, 0]).astype(np.int64)
        pixel_rows = np.rint(projected[:, 1]).astype(np.int64)
        inside = (
            (pixel_columns >= 0) & (pixel_columns < primary_width)
            & (pixel_rows >= 0) & (pixel_rows < primary_height)
        )
        pixel_columns = pixel_columns[inside]
        pixel_rows = pixel_rows[inside]
        z_values = points_primary[inside, 2]
        flat = pixel_rows * primary_width + pixel_columns
        order = np.argsort(z_values)
        unique_flat, first = np.unique(flat[order], return_index=True)
        registered.ravel()[unique_flat] = z_values[order[first]]

    centerlines = _component_centerlines(primary_mask, sample_spacing_px)
    output_tracks = []
    debug_primary = []
    radius = max(1, int(association_radius_px))
    sampled = sum(track.shape[0] for track in centerlines)
    fx, fy, cx, cy = (
        k_primary[0, 0], k_primary[1, 1],
        k_primary[0, 2], k_primary[1, 2],
    )
    for centerline in centerlines:
        ranged = []
        pixels = []
        for pixel in centerline:
            column = int(round(float(pixel[0])))
            row = int(round(float(pixel[1])))
            left, right = max(0, column - radius), min(
                primary_width, column + radius + 1
            )
            top, bottom = max(0, row - radius), min(
                primary_height, row + radius + 1
            )
            values = registered[top:bottom, left:right]
            values = values[np.isfinite(values)]
            if values.size == 0:
                continue
            low, high = np.percentile(values, (10.0, 90.0))
            if high - low > float(maximum_local_depth_spread_m):
                continue
            range_m = float(np.median(values))
            ranged.append((
                (float(pixel[0]) - cx) * range_m / fx,
                (float(pixel[1]) - cy) * range_m / fy,
                range_m,
            ))
            pixels.append(pixel)
        required = max(
            int(minimum_points_per_track),
            int(math.ceil(centerline.shape[0] * minimum_match_fraction)),
        )
        if len(ranged) < required:
            continue
        output_tracks.append(np.ascontiguousarray(
            ranged, dtype=np.float32
        ))
        debug_primary.extend(pixels)

    matched = sum(track.shape[0] for track in output_tracks)
    diagnostics = RangeDiagnostics(
        sampled_pixels=sampled,
        matched_pixels=matched,
        confidence=float(np.clip(matched / max(sampled, 1), 0.0, 1.0)),
        primary_pixels=np.asarray(
            debug_primary, dtype=np.float32
        ).reshape(-1, 2),
        secondary_pixels=np.empty((0, 2), dtype=np.float32),
    )
    return output_tracks, diagnostics, registered


def split_left_right_tracks(
    tracks: list[np.ndarray],
    minimum_points: int = 3,
) -> tuple[np.ndarray, np.ndarray]:
    """Select the outer left and right metric tracks in base FLU coordinates."""
    usable = [
        np.asarray(track, dtype=np.float32).reshape(-1, 3)
        for track in tracks
        if np.asarray(track).size >= 3 * int(minimum_points)
    ]
    if len(usable) < 2:
        empty = np.empty((0, 3), dtype=np.float32)
        return empty, empty.copy()
    usable.sort(key=lambda points: float(np.median(points[:, 1])))
    right = usable[0]
    left = usable[-1]
    if float(np.median(left[:, 1])) <= float(np.median(right[:, 1])):
        empty = np.empty((0, 3), dtype=np.float32)
        return empty, empty.copy()
    return left, right
