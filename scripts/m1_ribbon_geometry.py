"""Conservative image-space ribbon steering and front-cloud clearance."""

import math
from dataclasses import dataclass

import cv2
import numpy as np
from red_boundary_core import BoundaryLine, RedBoundaryConfig, red_mask_bgr


@dataclass(frozen=True)
class RibbonPair:
    left: BoundaryLine
    right: BoundaryLine
    image_height: int
    image_width: int
    confidence: float


def detect_ribbon_pair(image):
    """Fit the long red component on each image side, ignoring central props."""
    mask = red_mask_bgr(image, RedBoundaryConfig())
    height, width = mask.shape

    def side_line(start, end, expected_sign):
        crop = mask[:, start:end]
        count, labels, stats, _ = cv2.connectedComponentsWithStats(crop)
        candidates = [i for i in range(1, count)
                      if stats[i, cv2.CC_STAT_AREA] >= 180
                      and stats[i, cv2.CC_STAT_WIDTH] >= 0.07 * width
                      and stats[i, cv2.CC_STAT_HEIGHT] >= 0.025 * height
                      and stats[i, cv2.CC_STAT_WIDTH] >= 1.8 * stats[i, cv2.CC_STAT_HEIGHT]]
        if not candidates:
            return None
        index = max(candidates, key=lambda i: stats[i, cv2.CC_STAT_AREA])
        rows, local_columns = np.where(labels == index)
        columns = local_columns + start
        slope, intercept = np.polyfit(rows, columns, 1)
        if (slope * expected_sign < 0.7
                or np.median(np.abs(columns - (slope * rows + intercept))) > 36):
            return None
        return BoundaryLine(float(slope), float(intercept),
                            float(np.percentile(rows, 2)),
                            float(np.percentile(rows, 98)),
                            float(stats[index, cv2.CC_STAT_AREA]))

    left = side_line(0, int(0.47 * width), 1)
    right = side_line(int(0.58 * width), width, -1)
    if left is None or right is None:
        return None
    return RibbonPair(left, right, height, width, 0.9)


def ribbon_command(observation):
    """Return (forward m/s, yaw rad/s, reason) only for two observed edges."""
    if observation is None:
        return 0.0, 0.0, 'ribbons_missing'
    left, right = observation.left, observation.right
    height, width = observation.image_height, observation.image_width
    top = max(left.y_min, right.y_min)
    bottom = min(left.y_max, right.y_max)
    if bottom - top < 0.04 * height or observation.confidence < 0.35:
        return 0.0, 0.0, 'ribbon_overlap_insufficient'

    rows = [top + 0.25 * (bottom - top), top + 0.75 * (bottom - top)]
    centers = []
    for row in rows:
        left_x, right_x = left.x_at(row), right.x_at(row)
        lane_width = right_x - left_x
        if (lane_width < 0.32 * width or left_x >= 0.40 * width
                or right_x <= 0.60 * width):
            return 0.0, 0.0, 'ribbon_margin_insufficient'
        centers.append((left_x + right_x) * 0.5)

    half_width = (right.x_at(rows[1]) - left.x_at(rows[1])) * 0.5
    normalized = (0.7 * centers[0] + 0.3 * centers[1] - width * 0.5) / half_width
    if abs(normalized) > 0.55 or abs(centers[0] - centers[1]) > 0.30 * half_width:
        return 0.0, 0.0, 'ribbon_center_unreliable'
    return 0.10, float(np.clip(0.09 * normalized, -0.03, 0.03)), 'tracking_ribbons'


def front_cloud_clearance(points, lidar_to_base):
    """Nearest above-ground point in the swept straight body channel."""
    xyz = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    if xyz.shape[0] < 100 or not np.isfinite(xyz).all():
        return None
    transform = np.asarray(lidar_to_base, dtype=np.float64)
    if transform.shape != (4, 4) or not np.isfinite(transform).all():
        return None
    base = xyz @ transform[:3, :3].T + transform[:3, 3]
    relevant = (
        (base[:, 0] >= 0.55) & (base[:, 2] >= 0.12)
        & (base[:, 2] <= 1.30) & (np.abs(base[:, 1]) <= 0.41)
    )
    if not np.any(relevant):
        return math.inf
    return float(np.min(base[relevant, 0]) - 0.45)
