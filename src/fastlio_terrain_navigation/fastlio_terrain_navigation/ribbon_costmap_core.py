"""Pure helpers for adding observed ribbon boundaries to a terrain costmap."""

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
