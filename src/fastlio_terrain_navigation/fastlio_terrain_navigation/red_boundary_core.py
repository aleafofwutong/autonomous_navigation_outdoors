"""Classical red-ribbon detection and fail-closed lane control helpers."""

from dataclasses import dataclass
import math
from typing import Optional, Sequence, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class RedBoundaryConfig:
    hue_low_max: int = 12
    hue_high_min: int = 165
    saturation_min: int = 100
    value_min: int = 70
    morphology_kernel: int = 5
    hough_threshold: int = 24
    min_line_length_fraction: float = 0.08
    max_line_gap_fraction: float = 0.05
    min_vertical_span_fraction: float = 0.08
    roi_top_fraction: float = 0.05
    roi_bottom_fraction: float = 0.98
    lookahead_fraction: float = 0.55
    near_fraction: float = 0.88
    cluster_distance_fraction: float = 0.12
    min_lane_width_fraction: float = 0.16


@dataclass(frozen=True)
class BoundaryLine:
    """Image-space boundary represented as x = slope * y + intercept."""

    slope: float
    intercept: float
    y_min: float
    y_max: float
    support: float

    def x_at(self, y: float) -> float:
        return self.slope * float(y) + self.intercept

    def sample_pixels(self, count: int = 16) -> np.ndarray:
        rows = np.linspace(self.y_min, self.y_max, max(2, int(count)))
        columns = self.slope * rows + self.intercept
        return np.column_stack((columns, rows)).astype(np.float32)


@dataclass(frozen=True)
class LaneObservation:
    left: BoundaryLine
    right: BoundaryLine
    image_width: int
    image_height: int
    lookahead_y: float
    near_y: float
    center_error: float
    heading_error: float
    near_left_fraction: float
    near_right_fraction: float
    lane_width_fraction: float
    confidence: float


@dataclass(frozen=True)
class FollowCommand:
    linear_x: float
    angular_z: float
    safe: bool
    reason: str


@dataclass(frozen=True)
class GroundBoundary:
    """Locally straight road boundary represented as lateral y = m * x + b."""

    slope: float
    intercept: float
    x_min: float
    x_max: float
    residual: float

    def y_at(self, x: float) -> float:
        return self.slope * float(x) + self.intercept


@dataclass(frozen=True)
class GroundCorridor:
    left: GroundBoundary
    right: GroundBoundary
    lookahead_x: float
    center_offset: float
    heading_error: float
    minimum_width: float
    confidence: float


def _odd_kernel_size(value: int) -> int:
    value = max(1, int(value))
    return value if value % 2 else value + 1


def red_mask_bgr(image: np.ndarray, config: RedBoundaryConfig) -> np.ndarray:
    """Segment red pixels with the two HSV hue intervals around zero."""
    if image.ndim != 3 or image.shape[2] != 3:
        raise ValueError('expected a BGR image with shape HxWx3')
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    lower_red = cv2.inRange(
        hsv,
        (0, config.saturation_min, config.value_min),
        (config.hue_low_max, 255, 255),
    )
    upper_red = cv2.inRange(
        hsv,
        (config.hue_high_min, config.saturation_min, config.value_min),
        (179, 255, 255),
    )
    mask = cv2.bitwise_or(lower_red, upper_red)
    height = mask.shape[0]
    top = int(np.clip(config.roi_top_fraction, 0.0, 1.0) * height)
    bottom = int(np.clip(config.roi_bottom_fraction, 0.0, 1.0) * height)
    mask[:top] = 0
    mask[max(top, bottom):] = 0
    size = _odd_kernel_size(config.morphology_kernel)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)


def _line_parameters(segment: Sequence[int]):
    x1, y1, x2, y2 = (float(value) for value in segment)
    dy = y2 - y1
    if abs(dy) <= np.finfo(np.float32).eps:
        return None
    slope = (x2 - x1) / dy
    intercept = x1 - slope * y1
    length = math.hypot(x2 - x1, dy)
    return slope, intercept, min(y1, y2), max(y1, y2), length


def _fit_side(
    candidates,
    seed,
    near_y: float,
    lookahead_y: float,
    cluster_distance: float,
) -> Optional[BoundaryLine]:
    seed_near = seed[0] * near_y + seed[1]
    seed_lookahead = seed[0] * lookahead_y + seed[1]
    clustered = []
    for candidate in candidates:
        near = candidate[0] * near_y + candidate[1]
        lookahead = candidate[0] * lookahead_y + candidate[1]
        if (
            abs(near - seed_near) <= cluster_distance
            and abs(lookahead - seed_lookahead) <= cluster_distance
        ):
            clustered.append(candidate)
    if not clustered:
        return None
    rows = []
    columns = []
    weights = []
    for slope, intercept, y_min, y_max, length in clustered:
        rows.extend((y_min, y_max))
        columns.extend((slope * y_min + intercept, slope * y_max + intercept))
        weights.extend((length, length))
    coefficients = np.polyfit(rows, columns, 1, w=np.sqrt(weights))
    residuals = np.abs(
        np.asarray(columns) - np.polyval(coefficients, np.asarray(rows))
    )
    if residuals.size >= 6:
        cutoff = max(3.0, float(np.median(residuals)) * 2.5)
        keep = residuals <= cutoff
        if np.count_nonzero(keep) >= 4:
            coefficients = np.polyfit(
                np.asarray(rows)[keep],
                np.asarray(columns)[keep],
                1,
                w=np.sqrt(np.asarray(weights)[keep]),
            )
    return BoundaryLine(
        slope=float(coefficients[0]),
        intercept=float(coefficients[1]),
        y_min=float(min(item[2] for item in clustered)),
        y_max=float(max(item[3] for item in clustered)),
        support=float(sum(item[4] for item in clustered)),
    )


def detect_red_boundaries(
    image: np.ndarray,
    config: RedBoundaryConfig = RedBoundaryConfig(),
) -> Tuple[np.ndarray, Optional[LaneObservation]]:
    """Detect the two red road ribbons and estimate the visible corridor."""
    mask = red_mask_bgr(image, config)
    height, width = mask.shape
    min_length = max(12, int(width * config.min_line_length_fraction))
    max_gap = max(3, int(width * config.max_line_gap_fraction))
    lines = cv2.HoughLinesP(
        mask,
        rho=1.0,
        theta=np.pi / 180.0,
        threshold=max(5, int(config.hough_threshold)),
        minLineLength=min_length,
        maxLineGap=max_gap,
    )
    if lines is None:
        return mask, None

    minimum_span = height * config.min_vertical_span_fraction
    parsed = []
    for raw in lines.reshape(-1, 4):
        candidate = _line_parameters(raw)
        if candidate is None or candidate[3] - candidate[2] < minimum_span:
            continue
        parsed.append(candidate)
    if len(parsed) < 2:
        return mask, None

    # Evaluate only inside the rows actually supported by detected segments.
    # A ribbon above the camera approaches the optical horizon from above, so
    # extrapolating it to the bottom of the image reverses left and right.
    visible_top = float(np.percentile([item[2] for item in parsed], 10))
    visible_bottom = float(np.percentile([item[3] for item in parsed], 90))
    if visible_bottom - visible_top < minimum_span:
        return mask, None
    near_y = visible_top + 0.80 * (visible_bottom - visible_top)
    lookahead_y = visible_top + 0.35 * (visible_bottom - visible_top)
    image_center = 0.5 * width
    left_candidates = [
        item for item in parsed
        if item[0] * (0.5 * (item[2] + item[3])) + item[1]
        < image_center
    ]
    right_candidates = [
        item for item in parsed
        if item[0] * (0.5 * (item[2] + item[3])) + item[1]
        > image_center
    ]
    if not left_candidates or not right_candidates:
        return mask, None

    def seed_score(item):
        vertical_span = item[3] - item[2]
        return vertical_span + 0.25 * item[4]

    left_seed = max(left_candidates, key=seed_score)
    right_seed = max(right_candidates, key=seed_score)
    cluster_distance = width * config.cluster_distance_fraction
    left = _fit_side(
        left_candidates, left_seed, near_y, lookahead_y, cluster_distance
    )
    right = _fit_side(
        right_candidates, right_seed, near_y, lookahead_y, cluster_distance
    )
    if left is None or right is None:
        return mask, None

    left_near = left.x_at(near_y)
    right_near = right.x_at(near_y)
    left_lookahead = left.x_at(lookahead_y)
    right_lookahead = right.x_at(lookahead_y)
    near_width = right_near - left_near
    lookahead_width = right_lookahead - left_lookahead
    minimum_width = width * config.min_lane_width_fraction
    if min(near_width, lookahead_width) < minimum_width:
        return mask, None

    near_center = 0.5 * (left_near + right_near)
    lookahead_center = 0.5 * (left_lookahead + right_lookahead)
    half_width = max(0.5 * lookahead_width, 1.0)
    center_error = (lookahead_center - image_center) / half_width
    heading_error = (
        (lookahead_center - near_center)
        / max(abs(near_y - lookahead_y), 1.0)
    )
    near_left_fraction = (image_center - left_near) / near_width
    near_right_fraction = (right_near - image_center) / near_width
    vertical_support = min(
        (left.y_max - left.y_min) / max(height, 1),
        (right.y_max - right.y_min) / max(height, 1),
    )
    line_support = min(1.0, min(left.support, right.support) / width)
    confidence = float(np.clip(
        0.6 * vertical_support + 0.4 * line_support, 0, 1
    ))
    return mask, LaneObservation(
        left=left,
        right=right,
        image_width=width,
        image_height=height,
        lookahead_y=lookahead_y,
        near_y=near_y,
        center_error=float(center_error),
        heading_error=float(heading_error),
        near_left_fraction=float(near_left_fraction),
        near_right_fraction=float(near_right_fraction),
        lane_width_fraction=float(near_width / width),
        confidence=confidence,
    )


def compute_follow_command(
    observation: Optional[LaneObservation],
    nominal_speed: float = 0.25,
    max_angular_speed: float = 0.8,
    lateral_gain: float = 0.65,
    heading_gain: float = 1.1,
    minimum_confidence: float = 0.20,
    edge_stop_margin_fraction: float = 0.22,
    edge_slow_margin_fraction: float = 0.34,
    minimum_inward_turn: float = 0.25,
) -> FollowCommand:
    """Generate a bounded visual-servo command, stopping near either edge."""
    if observation is None:
        return FollowCommand(0.0, 0.0, False, 'both_boundaries_required')
    if observation.confidence < minimum_confidence:
        return FollowCommand(0.0, 0.0, False, 'low_detection_confidence')
    left_margin = observation.near_left_fraction
    right_margin = observation.near_right_fraction
    if left_margin <= 0.0 or right_margin <= 0.0:
        return FollowCommand(0.0, 0.0, False, 'robot_center_outside_corridor')

    angular = float(np.clip(
        -lateral_gain * observation.center_error
        - heading_gain * observation.heading_error,
        -max_angular_speed,
        max_angular_speed,
    ))
    closest_margin = min(left_margin, right_margin)
    if closest_margin <= edge_stop_margin_fraction:
        # Positive yaw is left. Close to the left ribbon, turn right; close to
        # the right ribbon, turn left. Translation stays locked until clear.
        inward_sign = -1.0 if left_margin < right_margin else 1.0
        angular = inward_sign * max(abs(angular), minimum_inward_turn)
        angular = float(np.clip(
            angular, -max_angular_speed, max_angular_speed
        ))
        return FollowCommand(0.0, angular, True, 'edge_margin_recovery')

    margin_scale = float(np.clip(
        (closest_margin - edge_stop_margin_fraction)
        / max(edge_slow_margin_fraction - edge_stop_margin_fraction, 1e-6),
        0.0,
        1.0,
    ))
    steering_scale = float(np.clip(
        1.0 - 0.65 * abs(observation.center_error), 0.20, 1.0
    ))
    confidence_scale = float(np.clip(
        observation.confidence / max(minimum_confidence, 1e-6), 0.35, 1.0
    ))
    return FollowCommand(
        linear_x=max(0.0, nominal_speed) * margin_scale
        * steering_scale * confidence_scale,
        angular_z=angular,
        safe=True,
        reason='tracking',
    )


def project_pixels_to_ribbon_ground(
    pixels: np.ndarray,
    intrinsics: Sequence[float],
    camera_position: Sequence[float],
    ribbon_height: float,
    camera_roll: float = 0.0,
    camera_pitch_down: float = 0.0,
    camera_yaw: float = 0.0,
    minimum_forward_distance: float = 0.10,
    maximum_forward_distance: float = 20.0,
) -> np.ndarray:
    """Project ribbon pixels onto the ground below its known horizontal plane.

    Pixel rays use the ROS optical convention. Returned points use base FLU
    coordinates and z=0, representing the road edge directly below the tape.
    """
    pixels = np.asarray(pixels, dtype=np.float64).reshape(-1, 2)
    fx, fy, cx, cy = (float(value) for value in intrinsics)
    if fx <= 0.0 or fy <= 0.0:
        raise ValueError('camera focal lengths must be positive')
    camera_position = np.asarray(camera_position, dtype=np.float64).reshape(3)
    optical = np.column_stack((
        np.ones(pixels.shape[0]),
        -(pixels[:, 0] - cx) / fx,
        -(pixels[:, 1] - cy) / fy,
    ))

    def rotation_x(angle):
        c, s = math.cos(angle), math.sin(angle)
        return np.array(((1, 0, 0), (0, c, -s), (0, s, c)))

    def rotation_y(angle):
        c, s = math.cos(angle), math.sin(angle)
        return np.array(((c, 0, s), (0, 1, 0), (-s, 0, c)))

    def rotation_z(angle):
        c, s = math.cos(angle), math.sin(angle)
        return np.array(((c, -s, 0), (s, c, 0), (0, 0, 1)))

    rotation = (
        rotation_z(camera_yaw)
        @ rotation_y(camera_pitch_down)
        @ rotation_x(camera_roll)
    )
    rays = optical @ rotation.T
    delta_height = float(ribbon_height) - camera_position[2]
    valid_vertical = np.abs(rays[:, 2]) > 1e-6
    scale = np.full(rays.shape[0], np.nan, dtype=np.float64)
    scale[valid_vertical] = delta_height / rays[valid_vertical, 2]
    projected = camera_position + scale[:, None] * rays
    valid = (
        np.isfinite(projected).all(axis=1)
        & (scale > 0.0)
        & (projected[:, 0] >= minimum_forward_distance)
        & (projected[:, 0] <= maximum_forward_distance)
    )
    result = projected[valid]
    result[:, 2] = 0.0
    return np.ascontiguousarray(result, dtype=np.float32)


def fit_ground_boundary(
    points: np.ndarray,
    minimum_longitudinal_span: float = 0.40,
    maximum_residual: float = 0.12,
) -> Optional[GroundBoundary]:
    """Robustly fit a local metric boundary to projected ribbon samples."""
    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] < 2:
        return None
    points = points[np.isfinite(points[:, :2]).all(axis=1)]
    if points.shape[0] < 6:
        return None
    longitudinal = points[:, 0]
    lateral = points[:, 1]
    span = float(np.ptp(longitudinal))
    if span < minimum_longitudinal_span:
        return None

    keep = np.ones(points.shape[0], dtype=bool)
    coefficients = np.polyfit(longitudinal, lateral, 1)
    for _ in range(2):
        residuals = np.abs(
            lateral - np.polyval(coefficients, longitudinal)
        )
        median = float(np.median(residuals[keep]))
        cutoff = max(0.02, min(maximum_residual, 2.5 * median))
        next_keep = residuals <= cutoff
        if np.count_nonzero(next_keep) < 6:
            break
        keep = next_keep
        coefficients = np.polyfit(longitudinal[keep], lateral[keep], 1)

    residual = float(np.sqrt(np.mean(
        np.square(
            lateral[keep]
            - np.polyval(coefficients, longitudinal[keep])
        )
    )))
    if residual > maximum_residual:
        return None
    return GroundBoundary(
        slope=float(coefficients[0]),
        intercept=float(coefficients[1]),
        x_min=float(np.min(longitudinal[keep])),
        x_max=float(np.max(longitudinal[keep])),
        residual=residual,
    )


def build_ground_corridor(
    left_points: np.ndarray,
    right_points: np.ndarray,
    image_confidence: float,
    lookahead_x: float = 1.50,
    maximum_near_extrapolation: float = 1.50,
    minimum_observed_forward: float = 1.20,
    minimum_lane_width: float = 1.00,
    maximum_lane_width: float = 5.00,
    minimum_longitudinal_span: float = 0.40,
    maximum_fit_residual: float = 0.12,
) -> Optional[GroundCorridor]:
    """Build a geometrically checked corridor below the two elevated tapes."""
    left = fit_ground_boundary(
        left_points, minimum_longitudinal_span, maximum_fit_residual
    )
    right = fit_ground_boundary(
        right_points, minimum_longitudinal_span, maximum_fit_residual
    )
    if left is None or right is None:
        return None
    if max(left.x_min, right.x_min) > maximum_near_extrapolation:
        return None
    if min(left.x_max, right.x_max) < minimum_observed_forward:
        return None

    checked_lookahead = min(
        max(0.20, float(lookahead_x)), left.x_max, right.x_max
    )
    stations = np.linspace(0.0, checked_lookahead, 9)
    widths = np.asarray([
        left.y_at(station) - right.y_at(station)
        for station in stations
    ])
    if (
        np.any(widths < minimum_lane_width)
        or np.any(widths > maximum_lane_width)
    ):
        return None
    center_now = 0.5 * (left.y_at(0.0) + right.y_at(0.0))
    center_ahead = 0.5 * (
        left.y_at(checked_lookahead) + right.y_at(checked_lookahead)
    )
    center_slope = 0.5 * (left.slope + right.slope)
    fit_scale = max(maximum_fit_residual, 1e-6)
    fit_confidence = math.exp(
        -max(left.residual, right.residual) / fit_scale
    )
    return GroundCorridor(
        left=left,
        right=right,
        lookahead_x=checked_lookahead,
        center_offset=float(0.35 * center_now + 0.65 * center_ahead),
        heading_error=float(math.atan(center_slope)),
        minimum_width=float(np.min(widths)),
        confidence=float(np.clip(image_confidence * fit_confidence, 0.0, 1.0)),
    )


def _footprint_clearance(
    corridor: GroundCorridor,
    pose_x: float,
    pose_y: float,
    pose_yaw: float,
    footprint_front: float,
    footprint_rear: float,
    footprint_half_width: float,
) -> float:
    longitudinal = np.linspace(-footprint_rear, footprint_front, 3)
    lateral = np.linspace(-footprint_half_width, footprint_half_width, 3)
    local_x, local_y = np.meshgrid(longitudinal, lateral, indexing='xy')
    cosine = math.cos(pose_yaw)
    sine = math.sin(pose_yaw)
    points_x = pose_x + cosine * local_x - sine * local_y
    points_y = pose_y + sine * local_x + cosine * local_y
    left_clearance = np.asarray([
        corridor.left.y_at(x) for x in points_x.ravel()
    ]).reshape(points_x.shape) - points_y
    right_clearance = points_y - np.asarray([
        corridor.right.y_at(x) for x in points_x.ravel()
    ]).reshape(points_x.shape)
    return float(min(np.min(left_clearance), np.min(right_clearance)))


def command_stays_inside_corridor(
    corridor: GroundCorridor,
    linear_x: float,
    angular_z: float,
    footprint_front: float,
    footprint_rear: float,
    footprint_half_width: float,
    safety_margin: float,
    prediction_horizon: float,
    prediction_step: float = 0.10,
) -> bool:
    """Check a unicycle command against the inflated footprint sweep."""
    samples = max(1, int(math.ceil(prediction_horizon / prediction_step)))
    for time_s in np.linspace(0.0, prediction_horizon, samples + 1):
        yaw = angular_z * time_s
        if abs(angular_z) < 1e-6:
            pose_x = linear_x * time_s
            pose_y = 0.0
        else:
            radius = linear_x / angular_z
            pose_x = radius * math.sin(yaw)
            pose_y = radius * (1.0 - math.cos(yaw))
        if _footprint_clearance(
            corridor,
            pose_x,
            pose_y,
            yaw,
            footprint_front,
            footprint_rear,
            footprint_half_width,
        ) < safety_margin:
            return False
    return True


def compute_metric_follow_command(
    corridor: Optional[GroundCorridor],
    nominal_speed: float = 0.25,
    max_angular_speed: float = 0.8,
    lateral_gain: float = 0.65,
    heading_gain: float = 1.1,
    minimum_confidence: float = 0.12,
    footprint_front: float = 0.45,
    footprint_rear: float = 0.45,
    footprint_half_width: float = 0.36,
    boundary_safety_margin: float = 0.18,
    boundary_slow_clearance: float = 0.35,
    prediction_horizon: float = 0.80,
) -> FollowCommand:
    """Follow the metric centerline while keeping the swept body in bounds."""
    if corridor is None:
        return FollowCommand(0.0, 0.0, False, 'metric_boundaries_invalid')
    if corridor.confidence < minimum_confidence:
        return FollowCommand(0.0, 0.0, False, 'low_metric_confidence')
    current_clearance = _footprint_clearance(
        corridor,
        0.0,
        0.0,
        0.0,
        footprint_front,
        footprint_rear,
        footprint_half_width,
    )
    if current_clearance < boundary_safety_margin:
        return FollowCommand(0.0, 0.0, False, 'boundary_clearance_stop')

    angular = float(np.clip(
        lateral_gain * corridor.center_offset
        + heading_gain * corridor.heading_error,
        -max_angular_speed,
        max_angular_speed,
    ))
    clearance_scale = float(np.clip(
        (current_clearance - boundary_safety_margin)
        / max(boundary_slow_clearance, 1e-6),
        0.0,
        1.0,
    ))
    steering_scale = float(np.clip(
        1.0 - abs(angular) / max(max_angular_speed, 1e-6), 0.25, 1.0
    ))
    speed = max(0.0, nominal_speed) * clearance_scale * steering_scale
    for scale in (1.0, 0.75, 0.50, 0.25):
        candidate_speed = speed * scale
        if command_stays_inside_corridor(
            corridor,
            candidate_speed,
            angular,
            footprint_front,
            footprint_rear,
            footprint_half_width,
            boundary_safety_margin,
            prediction_horizon,
        ):
            return FollowCommand(
                candidate_speed, angular, True, 'tracking_metric_corridor'
            )
    return FollowCommand(0.0, 0.0, False, 'predicted_boundary_violation')


def terrain_corridor_is_clear(
    costs: np.ndarray,
    resolution: float,
    origin_x: float,
    origin_y: float,
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    stop_distance: float,
    half_width: float,
    maximum_cost: int = 70,
) -> bool:
    """Check a forward rectangular footprint sweep in a terrain cost grid."""
    costs = np.asarray(costs)
    if costs.ndim != 2 or resolution <= 0.0:
        return False
    # Include the body behind its rotation center so in-place boundary
    # recovery cannot swing the rear footprint through an obstacle.
    longitudinal = np.arange(
        -half_width, stop_distance + resolution, resolution
    )
    lateral = np.arange(-half_width, half_width + resolution, resolution)
    forward, side = np.meshgrid(longitudinal, lateral, indexing='xy')
    cosine = math.cos(robot_yaw)
    sine = math.sin(robot_yaw)
    world_x = robot_x + cosine * forward - sine * side
    world_y = robot_y + sine * forward + cosine * side
    columns = np.floor((world_x - origin_x) / resolution).astype(np.int64)
    rows = np.floor((world_y - origin_y) / resolution).astype(np.int64)
    valid = (
        (rows >= 0) & (rows < costs.shape[0])
        & (columns >= 0) & (columns < costs.shape[1])
    )
    if not np.all(valid):
        return False
    sampled = costs[rows, columns]
    return bool(np.all((sampled >= 0) & (sampled < maximum_cost)))
