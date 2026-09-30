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
    component_min_area_fraction: float = 0.0008
    component_min_span_fraction: float = 0.12
    component_min_aspect_ratio: float = 7.0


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
    curvature: float = 0.0

    def y_at(self, x: float) -> float:
        x = float(x)
        if x < self.x_min and self.x_min > 0.0 and self.curvature != 0.0:
            # Extend measured curvature through at most 0.5 m of the camera
            # blind area, then use the tangent at that anchor. A tangent from
            # x_min shifts nearby bends sideways across the body; extending a
            # distant bend all the way to x=0 invents curvature under a robot
            # that has not reached the bend yet.
            curve_anchor = max(0.0, self.x_min - 0.50)
            near_x = max(x, curve_anchor)
            near_y = (
                self.curvature * near_x * near_x
                + self.slope * near_x
                + self.intercept
            )
            if x == near_x:
                return near_y
            tangent = 2.0 * self.curvature * near_x + self.slope
            return near_y + tangent * (x - near_x)
        fitted_x = float(np.clip(x, self.x_min, self.x_max))
        fitted_y = (
            self.curvature * fitted_x * fitted_x
            + self.slope * fitted_x
            + self.intercept
        )
        if x == fitted_x:
            return fitted_y
        tangent = 2.0 * self.curvature * fitted_x + self.slope
        return fitted_y + tangent * (x - fitted_x)

    def slope_at(self, x: float) -> float:
        fitted_x = float(np.clip(float(x), self.x_min, self.x_max))
        return 2.0 * self.curvature * fitted_x + self.slope


@dataclass(frozen=True)
class GroundCorridor:
    left: GroundBoundary
    right: GroundBoundary
    lookahead_x: float
    center_offset: float
    heading_error: float
    minimum_width: float
    confidence: float
    center_curvature: float = 0.0


def sample_ground_centerline(
    corridor: GroundCorridor,
    start_x: float,
    maximum_distance: float,
    count: int = 64,
) -> np.ndarray:
    """Sample the ribbon corridor center as ``x, y, yaw`` poses."""
    start_x = max(
        float(start_x), corridor.left.x_min, corridor.right.x_min
    )
    end_x = min(
        float(maximum_distance),
        max(
            corridor.lookahead_x,
            min(corridor.left.x_max, corridor.right.x_max),
        ),
    )
    if end_x <= start_x:
        return np.empty((0, 3), dtype=np.float32)
    forward = np.linspace(start_x, end_x, max(2, int(count)))
    lateral = 0.5 * np.asarray([
        corridor.left.y_at(x) + corridor.right.y_at(x)
        for x in forward
    ])
    center_slope = 0.5 * np.asarray([
        corridor.left.slope_at(x) + corridor.right.slope_at(x)
        for x in forward
    ])
    return np.column_stack((
        forward, lateral, np.arctan(center_slope)
    )).astype(np.float32)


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


def filter_ribbon_components(
    mask: np.ndarray,
    minimum_area_fraction: float = 0.0008,
    minimum_span_fraction: float = 0.12,
    minimum_aspect_ratio: float = 7.0,
) -> np.ndarray:
    """Keep long, thin red components that have physical tape geometry."""
    mask = np.asarray(mask)
    if mask.ndim != 2:
        raise ValueError('expected a single-channel mask')
    binary = np.asarray(mask > 0, dtype=np.uint8)
    component_count, labels, statistics, _ = (
        cv2.connectedComponentsWithStats(binary, connectivity=8)
    )
    height, width = binary.shape
    minimum_area = max(
        24,
        int(round(height * width * float(minimum_area_fraction))),
    )
    minimum_span = max(12.0, width * float(minimum_span_fraction))
    filtered = np.zeros_like(binary)
    for label in range(1, component_count):
        area = int(statistics[label, cv2.CC_STAT_AREA])
        if area < minimum_area:
            continue
        rows, columns = np.nonzero(labels == label)
        points = np.column_stack((columns, rows)).astype(np.float64)
        if points.shape[0] < 8:
            continue
        centered = points - np.mean(points, axis=0)
        covariance = centered.T @ centered / max(points.shape[0] - 1, 1)
        eigenvalues, eigenvectors = np.linalg.eigh(covariance)
        major_axis = eigenvectors[:, int(np.argmax(eigenvalues))]
        minor_axis = np.array((-major_axis[1], major_axis[0]))
        major_coordinate = centered @ major_axis
        minor_coordinate = centered @ minor_axis
        major_span = float(
            np.percentile(major_coordinate, 98.0)
            - np.percentile(major_coordinate, 2.0)
        )
        minor_span = max(
            float(
                np.percentile(minor_coordinate, 95.0)
                - np.percentile(minor_coordinate, 5.0)
            ),
            1.0,
        )
        if (
            major_span < minimum_span
            or major_span / minor_span < float(minimum_aspect_ratio)
        ):
            continue
        filtered[labels == label] = 255
    return filtered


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
    mask = filter_ribbon_components(
        red_mask_bgr(image, config),
        minimum_area_fraction=config.component_min_area_fraction,
        minimum_span_fraction=config.component_min_span_fraction,
        minimum_aspect_ratio=config.component_min_aspect_ratio,
    )
    height, width = mask.shape
    component_count, _ = cv2.connectedComponents(
        np.asarray(mask > 0, dtype=np.uint8), connectivity=8
    )
    # A driveable corridor needs two physically separate tapes. This prevents
    # the two long sides of one red object from becoming false lane edges.
    if component_count - 1 < 2:
        return mask, None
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


def _camera_rotation(
    camera_roll: float,
    camera_pitch_down: float,
    camera_yaw: float,
) -> np.ndarray:
    """Return the optical-FLU to base-FLU camera rotation."""
    def rotation_x(angle):
        c, s = math.cos(angle), math.sin(angle)
        return np.array(((1, 0, 0), (0, c, -s), (0, s, c)))

    def rotation_y(angle):
        c, s = math.cos(angle), math.sin(angle)
        return np.array(((c, 0, s), (0, 1, 0), (-s, 0, c)))

    def rotation_z(angle):
        c, s = math.cos(angle), math.sin(angle)
        return np.array(((c, -s, 0), (s, c, 0), (0, 0, 1)))

    return (
        rotation_z(camera_yaw)
        @ rotation_y(camera_pitch_down)
        @ rotation_x(camera_roll)
    )


def project_base_points_to_pixels(
    points: np.ndarray,
    intrinsics: Sequence[float],
    camera_position: Sequence[float],
    camera_roll: float = 0.0,
    camera_pitch_down: float = 0.0,
    camera_yaw: float = 0.0,
    minimum_camera_depth: float = 1e-4,
) -> np.ndarray:
    """Project base-FLU points into pixels.

    Points behind the camera are dropped from the returned array.
    """
    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] < 3:
        raise ValueError('expected base points with shape Nx3')
    fx, fy, cx, cy = (float(value) for value in intrinsics)
    if fx <= 0.0 or fy <= 0.0:
        raise ValueError('camera focal lengths must be positive')
    camera_position = np.asarray(camera_position, dtype=np.float64).reshape(3)
    rotation = _camera_rotation(
        camera_roll, camera_pitch_down, camera_yaw
    )
    base_vectors = points[:, :3] - camera_position
    optical = base_vectors @ rotation
    valid = (
        np.isfinite(optical).all(axis=1)
        & (optical[:, 0] > max(float(minimum_camera_depth), 0.0))
    )
    optical = optical[valid]
    if optical.shape[0] == 0:
        return np.empty((0, 2), dtype=np.float32)
    pixels = np.column_stack((
        cx - fx * optical[:, 1] / optical[:, 0],
        cy - fy * optical[:, 2] / optical[:, 0],
    ))
    return np.ascontiguousarray(pixels, dtype=np.float32)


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

    rotation = _camera_rotation(
        camera_roll, camera_pitch_down, camera_yaw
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


def extract_width_ranged_ribbon_tracks(
    mask: np.ndarray,
    intrinsics: Sequence[float],
    ribbon_width: float = 0.04,
    camera_x: float = 0.0,
    camera_y: float = 0.0,
    camera_yaw: float = 0.0,
    minimum_component_area_fraction: float = 0.0008,
    minimum_component_span_fraction: float = 0.12,
    minimum_component_aspect_ratio: float = 1.8,
    sample_spacing_px: float = 28.0,
    minimum_forward_distance: float = 0.20,
    maximum_forward_distance: float = 8.0,
    maximum_tracks: int = 4,
) -> list[np.ndarray]:
    """Range long red tape components from their known physical width.

    This semantic-map path is deliberately independent of the two-sided road
    corridor detector. A single tape may be mapped even when an occlusion
    prevents safe visual following. The four-centimetre tape width provides
    monocular scale; compact red lamps and signs are rejected by component
    span and aspect ratio before projection.
    """
    mask = np.asarray(mask)
    if mask.ndim != 2 or ribbon_width <= 0.0:
        return []
    fx, fy, cx, _ = (float(value) for value in intrinsics)
    if fx <= 0.0 or fy <= 0.0:
        raise ValueError('camera focal lengths must be positive')
    binary = np.asarray(mask > 0, dtype=np.uint8)
    component_count, labels, statistics, _ = (
        cv2.connectedComponentsWithStats(binary, connectivity=8)
    )
    image_height, image_width = binary.shape
    minimum_area = max(
        24,
        int(round(
            image_height * image_width
            * float(minimum_component_area_fraction)
        )),
    )
    minimum_span = max(
        12.0,
        image_width * float(minimum_component_span_fraction),
    )
    focal_for_width = math.sqrt(fx * fy)
    candidates = []
    for label in range(1, component_count):
        area = int(statistics[label, cv2.CC_STAT_AREA])
        if area < minimum_area:
            continue
        rows, columns = np.nonzero(labels == label)
        pixels = np.column_stack((columns, rows)).astype(np.float32)
        if pixels.shape[0] < 8:
            continue
        centered = pixels - np.mean(pixels, axis=0)
        covariance = centered.T @ centered / max(pixels.shape[0] - 1, 1)
        eigenvalues, eigenvectors = np.linalg.eigh(covariance)
        major_axis = eigenvectors[:, int(np.argmax(eigenvalues))]
        minor_axis = np.array((-major_axis[1], major_axis[0]))
        major_coordinate = centered @ major_axis
        minor_coordinate = centered @ minor_axis
        major_span = float(np.ptp(major_coordinate))
        minor_span = max(float(np.ptp(minor_coordinate)), 1.0)
        if (
            major_span < minimum_span
            or major_span / minor_span
            < float(minimum_component_aspect_ratio)
        ):
            continue

        spacing = max(float(sample_spacing_px), 4.0)
        bin_count = max(2, int(math.ceil(major_span / spacing)))
        edges = np.linspace(
            float(np.min(major_coordinate)),
            float(np.max(major_coordinate)),
            bin_count + 1,
        )
        track = []
        for index in range(bin_count):
            in_bin = (
                (major_coordinate >= edges[index])
                & (
                    (major_coordinate <= edges[index + 1])
                    if index == bin_count - 1
                    else (major_coordinate < edges[index + 1])
                )
            )
            if np.count_nonzero(in_bin) < 8:
                continue
            local_minor = minor_coordinate[in_bin]
            pixel_width = float(
                np.percentile(local_minor, 95.0)
                - np.percentile(local_minor, 5.0)
            )
            if pixel_width < 1.5:
                continue
            forward = focal_for_width * float(ribbon_width) / pixel_width
            if not (
                float(minimum_forward_distance) <= forward
                <= float(maximum_forward_distance)
            ):
                continue
            center = np.median(pixels[in_bin], axis=0)
            lateral = -(float(center[0]) - cx) * forward / fx
            cosine = math.cos(float(camera_yaw))
            sine = math.sin(float(camera_yaw))
            track.append((
                float(camera_x) + cosine * forward - sine * lateral,
                float(camera_y) + sine * forward + cosine * lateral,
                0.0,
            ))
        if len(track) >= 2:
            candidates.append((
                area,
                np.ascontiguousarray(track, dtype=np.float32),
            ))
    candidates.sort(key=lambda item: item[0], reverse=True)
    return [track for _, track in candidates[:max(1, int(maximum_tracks))]]


def transform_planar_ground_points(
    points: np.ndarray,
    pose: Sequence[float],
    inverse: bool = False,
) -> np.ndarray:
    """Transform XYZ ground points between a planar body and world frame."""
    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] < 3:
        raise ValueError('expected ground points with shape Nx3')
    pose_x, pose_y, pose_yaw = (float(value) for value in pose)
    cosine = math.cos(pose_yaw)
    sine = math.sin(pose_yaw)
    result = np.array(points[:, :3], copy=True)
    if inverse:
        shifted_x = points[:, 0] - pose_x
        shifted_y = points[:, 1] - pose_y
        result[:, 0] = cosine * shifted_x + sine * shifted_y
        result[:, 1] = -sine * shifted_x + cosine * shifted_y
    else:
        result[:, 0] = pose_x + cosine * points[:, 0] - sine * points[:, 1]
        result[:, 1] = pose_y + sine * points[:, 0] + cosine * points[:, 1]
    return np.ascontiguousarray(result, dtype=np.float32)


def extract_metric_boundary_points(
    mask: np.ndarray,
    intrinsics: Sequence[float],
    camera_position: Sequence[float],
    ribbon_height: float,
    camera_roll: float = 0.0,
    camera_pitch_down: float = 0.0,
    camera_yaw: float = 0.0,
    maximum_forward_distance: float = 8.0,
    longitudinal_bin_size: float = 0.20,
    minimum_lateral_separation: float = 0.55,
    minimum_cluster_pixels: int = 2,
    expected_lane_width: float = 0.0,
) -> Tuple[np.ndarray, np.ndarray]:
    """Split projected red pixels into metric left and right boundary tracks.

    This is a classical inverse-perspective histogram method. Within each
    longitudinal bin, the largest lateral gap separates the two tape modes.
    Bins containing only one red object are rejected rather than invented.
    """
    mask = np.asarray(mask)
    if mask.ndim != 2 or longitudinal_bin_size <= 0.0:
        empty = np.empty((0, 3), dtype=np.float32)
        return empty, empty.copy()
    rows, columns = np.nonzero(mask)
    if rows.size == 0:
        empty = np.empty((0, 3), dtype=np.float32)
        return empty, empty.copy()
    maximum_samples = 16000
    stride = max(1, int(math.ceil(rows.size / maximum_samples)))
    pixels = np.column_stack((columns[::stride], rows[::stride]))
    projected = project_pixels_to_ribbon_ground(
        pixels,
        intrinsics,
        camera_position,
        ribbon_height,
        camera_roll=camera_roll,
        camera_pitch_down=camera_pitch_down,
        camera_yaw=camera_yaw,
        maximum_forward_distance=maximum_forward_distance,
    )
    if projected.shape[0] < 2 * minimum_cluster_pixels:
        empty = np.empty((0, 3), dtype=np.float32)
        return empty, empty.copy()

    bin_ids = np.floor(
        projected[:, 0] / float(longitudinal_bin_size)
    ).astype(np.int64)
    paired_bins = []
    single_bins = []
    for bin_id in np.unique(bin_ids):
        points = projected[bin_ids == bin_id]
        if points.shape[0] < minimum_cluster_pixels:
            continue
        order = np.argsort(points[:, 1])
        ordered = points[order]
        gaps = np.diff(ordered[:, 1])
        if (
            points.shape[0] < 2 * minimum_cluster_pixels
            or gaps.size == 0
        ):
            single_bins.append((
                float(np.median(points[:, 0])),
                float(np.median(points[:, 1])),
            ))
            continue
        split = int(np.argmax(gaps)) + 1
        if float(gaps[split - 1]) < minimum_lateral_separation:
            single_bins.append((
                float(np.median(points[:, 0])),
                float(np.median(points[:, 1])),
            ))
            continue
        right_cluster = ordered[:split]
        left_cluster = ordered[split:]
        if (
            right_cluster.shape[0] < minimum_cluster_pixels
            or left_cluster.shape[0] < minimum_cluster_pixels
        ):
            continue
        left_x = float(np.median(left_cluster[:, 0]))
        left_y = float(np.median(left_cluster[:, 1]))
        right_x = float(np.median(right_cluster[:, 0]))
        right_y = float(np.median(right_cluster[:, 1]))
        raw_center_x = 0.5 * (left_x + right_x)
        scale = 1.0
        observed_width = left_y - right_y
        if expected_lane_width > 0.0:
            scale = expected_lane_width / max(observed_width, 1e-6)
            if scale < 0.4 or scale > 2.5:
                continue
            camera_x = float(camera_position[0])
            camera_y = float(camera_position[1])
            left_x = camera_x + scale * (left_x - camera_x)
            right_x = camera_x + scale * (right_x - camera_x)
            left_y = camera_y + scale * (left_y - camera_y)
            right_y = camera_y + scale * (right_y - camera_y)
        paired_bins.append((
            left_x, left_y, right_x, right_y, raw_center_x, scale
        ))

    left_points = [(item[0], item[1], 0.0) for item in paired_bins]
    right_points = [(item[2], item[3], 0.0) for item in paired_bins]
    if paired_bins:
        paired_x = np.asarray([item[4] for item in paired_bins])
        paired_left = np.asarray([item[1] for item in paired_bins])
        paired_right = np.asarray([item[3] for item in paired_bins])
        for point_x, point_y in single_bins:
            nearest = int(np.argmin(np.abs(paired_x - point_x)))
            longitudinal_gap = abs(float(paired_x[nearest]) - point_x)
            if longitudinal_gap > 2.25 * longitudinal_bin_size:
                continue
            scale = float(paired_bins[nearest][5])
            point_x = float(camera_position[0]) + scale * (
                point_x - float(camera_position[0])
            )
            point_y = float(camera_position[1]) + scale * (
                point_y - float(camera_position[1])
            )
            reference_x = 0.5 * (
                paired_bins[nearest][0] + paired_bins[nearest][2]
            )
            longitudinal_gap = abs(reference_x - point_x)
            left_distance = abs(point_y - float(paired_left[nearest]))
            right_distance = abs(point_y - float(paired_right[nearest]))
            continuity_limit = (
                0.5 * minimum_lateral_separation
                + 0.75 * longitudinal_gap
            )
            ambiguity_margin = 0.25 * minimum_lateral_separation
            if (
                left_distance <= continuity_limit
                and left_distance + ambiguity_margin < right_distance
            ):
                left_points.append((point_x, point_y, 0.0))
            elif (
                right_distance <= continuity_limit
                and right_distance + ambiguity_margin < left_distance
            ):
                right_points.append((point_x, point_y, 0.0))
    left_points.sort(key=lambda point: point[0])
    right_points.sort(key=lambda point: point[0])
    return (
        np.ascontiguousarray(left_points, dtype=np.float32).reshape(-1, 3),
        np.ascontiguousarray(right_points, dtype=np.float32).reshape(-1, 3),
    )


def infer_metric_boundary_pair_from_single_track(
    mask: np.ndarray,
    intrinsics: Sequence[float],
    camera_position: Sequence[float],
    ribbon_height: float,
    expected_lane_width: float,
    camera_roll: float = 0.0,
    camera_pitch_down: float = 0.0,
    camera_yaw: float = 0.0,
    maximum_forward_distance: float = 8.0,
    longitudinal_bin_size: float = 0.20,
    minimum_lateral_separation: float = 0.55,
    minimum_cluster_pixels: int = 2,
) -> Tuple[np.ndarray, np.ndarray]:
    """Infer the hidden tape only when one unambiguous side remains visible.

    Tight bends can move the near part of one boundary outside a wide-angle
    camera. The remaining long component still establishes the road tangent.
    Its near-field lateral sign identifies the side, and the measured course
    width supplies the opposite edge. A centered track is ambiguous and is
    rejected instead of guessing.
    """
    mask = np.asarray(mask)
    empty = np.empty((0, 3), dtype=np.float32)
    if (
        mask.ndim != 2
        or longitudinal_bin_size <= 0.0
        or expected_lane_width <= 0.0
    ):
        return empty, empty.copy()
    component_count, _ = cv2.connectedComponents(
        np.asarray(mask > 0, dtype=np.uint8), connectivity=8
    )
    if component_count - 1 != 1:
        return empty, empty.copy()
    rows, columns = np.nonzero(mask)
    if rows.size < max(8, int(minimum_cluster_pixels)):
        return empty, empty.copy()
    maximum_samples = 16000
    stride = max(1, int(math.ceil(rows.size / maximum_samples)))
    projected = project_pixels_to_ribbon_ground(
        np.column_stack((columns[::stride], rows[::stride])),
        intrinsics,
        camera_position,
        ribbon_height,
        camera_roll=camera_roll,
        camera_pitch_down=camera_pitch_down,
        camera_yaw=camera_yaw,
        maximum_forward_distance=maximum_forward_distance,
    )
    if projected.shape[0] < max(3, int(minimum_cluster_pixels)):
        return empty, empty.copy()
    bins = np.floor(
        projected[:, 0] / float(longitudinal_bin_size)
    ).astype(np.int64)
    track = []
    for bin_id in np.unique(bins):
        samples = projected[bins == bin_id]
        if samples.shape[0] < int(minimum_cluster_pixels):
            continue
        track.append((
            float(np.median(samples[:, 0])),
            float(np.median(samples[:, 1])),
            0.0,
        ))
    if len(track) < 3:
        return empty, empty.copy()
    track = np.ascontiguousarray(track, dtype=np.float32)
    track = track[np.argsort(track[:, 0])]
    near_count = min(3, track.shape[0])
    near_lateral = float(np.median(track[:near_count, 1]))
    side_threshold = max(
        0.25 * float(expected_lane_width),
        0.5 * float(minimum_lateral_separation),
    )
    if near_lateral <= -side_threshold:
        right = track
        left = track.copy()
        left[:, 1] += float(expected_lane_width)
    elif near_lateral >= side_threshold:
        left = track
        right = track.copy()
        right[:, 1] -= float(expected_lane_width)
    else:
        return empty, empty.copy()
    return (
        np.ascontiguousarray(left, dtype=np.float32),
        np.ascontiguousarray(right, dtype=np.float32),
    )


def fit_ground_boundary(
    points: np.ndarray,
    minimum_longitudinal_span: float = 0.40,
    maximum_residual: float = 0.12,
    polynomial_order: int = 1,
) -> Optional[GroundBoundary]:
    """Robustly fit a local metric boundary to projected ribbon samples."""
    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] < 2:
        return None
    points = points[np.isfinite(points[:, :2]).all(axis=1)]
    polynomial_order = int(np.clip(polynomial_order, 1, 2))
    minimum_samples = max(3, polynomial_order + 2)
    if points.shape[0] < minimum_samples:
        return None
    longitudinal = points[:, 0]
    lateral = points[:, 1]
    span = float(np.ptp(longitudinal))
    if span < minimum_longitudinal_span:
        return None

    keep = np.ones(points.shape[0], dtype=bool)
    coefficients = np.polyfit(longitudinal, lateral, polynomial_order)
    for _ in range(2):
        residuals = np.abs(
            lateral - np.polyval(coefficients, longitudinal)
        )
        median = float(np.median(residuals[keep]))
        cutoff = max(0.02, min(maximum_residual, 2.5 * median))
        next_keep = residuals <= cutoff
        if np.count_nonzero(next_keep) < minimum_samples:
            break
        keep = next_keep
        coefficients = np.polyfit(
            longitudinal[keep], lateral[keep], polynomial_order
        )

    residual = float(np.sqrt(np.mean(
        np.square(
            lateral[keep]
            - np.polyval(coefficients, longitudinal[keep])
        )
    )))
    if residual > maximum_residual:
        return None
    if polynomial_order == 2:
        curvature, slope, intercept = coefficients
    else:
        slope, intercept = coefficients
        curvature = 0.0
    return GroundBoundary(
        slope=float(slope),
        intercept=float(intercept),
        x_min=float(np.min(longitudinal[keep])),
        x_max=float(np.max(longitudinal[keep])),
        residual=residual,
        curvature=float(curvature),
    )


def _fit_paired_corridor_boundaries(
    left_points: np.ndarray,
    right_points: np.ndarray,
    minimum_lane_width: float,
    maximum_lane_width: float,
    minimum_longitudinal_span: float,
    maximum_fit_residual: float,
    polynomial_order: int,
) -> Optional[Tuple[GroundBoundary, GroundBoundary]]:
    """Fit one centerline from paired bins and keep the narrowest width.

    The inverse-perspective extractor emits the left and right median from the
    same longitudinal bin. Fitting those edges independently makes short arc
    observations diverge badly when extrapolated back to the body. A shared
    centerline preserves the observed corridor geometry, while the minimum
    paired width is a conservative bound for footprint checking.
    """
    left_points = np.asarray(left_points, dtype=np.float64)
    right_points = np.asarray(right_points, dtype=np.float64)
    minimum_samples = max(3, int(polynomial_order) + 2)
    if (
        left_points.ndim != 2 or right_points.ndim != 2
        or left_points.shape[1] < 2 or right_points.shape[1] < 2
        or left_points.shape[0] < minimum_samples
        or right_points.shape[0] < minimum_samples
    ):
        return None
    left_points = left_points[
        np.isfinite(left_points[:, :2]).all(axis=1)
    ]
    right_points = right_points[
        np.isfinite(right_points[:, :2]).all(axis=1)
    ]
    if (
        left_points.shape[0] < minimum_samples
        or right_points.shape[0] < minimum_samples
    ):
        return None

    left_points = left_points[np.argsort(left_points[:, 0])]
    right_points = right_points[np.argsort(right_points[:, 0])]
    combined_x = np.unique(np.concatenate((
        left_points[:, 0], right_points[:, 0]
    )))
    spacings = np.diff(combined_x)
    spacings = spacings[spacings > 1e-4]
    typical_spacing = (
        float(np.median(spacings)) if spacings.size else 0.10
    )
    maximum_pair_mismatch = max(0.08, 0.5 * typical_spacing)
    paired_left = []
    paired_right = []
    left_index = 0
    right_index = 0
    while (
        left_index < left_points.shape[0]
        and right_index < right_points.shape[0]
    ):
        difference = (
            left_points[left_index, 0] - right_points[right_index, 0]
        )
        if abs(difference) <= maximum_pair_mismatch:
            paired_left.append(left_points[left_index])
            paired_right.append(right_points[right_index])
            left_index += 1
            right_index += 1
        elif difference < 0.0:
            left_index += 1
        else:
            right_index += 1
    if len(paired_left) < minimum_samples:
        return None
    paired_left = np.asarray(paired_left)
    paired_right = np.asarray(paired_right)
    widths = paired_left[:, 1] - paired_right[:, 1]
    if (
        np.any(widths < minimum_lane_width)
        or np.any(widths > maximum_lane_width)
    ):
        return None

    half_width = 0.5 * float(np.min(widths))
    center_points = np.vstack((
        np.column_stack((
            left_points[:, 0],
            left_points[:, 1] - half_width,
            np.zeros(left_points.shape[0], dtype=np.float64),
        )),
        np.column_stack((
            right_points[:, 0],
            right_points[:, 1] + half_width,
            np.zeros(right_points.shape[0], dtype=np.float64),
        )),
    ))
    center = fit_ground_boundary(
        center_points,
        minimum_longitudinal_span,
        maximum_fit_residual,
        polynomial_order,
    )
    if center is None:
        return None
    common = {
        'slope': center.slope,
        'x_min': center.x_min,
        'x_max': center.x_max,
        'residual': center.residual,
        'curvature': center.curvature,
    }
    return (
        GroundBoundary(intercept=center.intercept + half_width, **common),
        GroundBoundary(intercept=center.intercept - half_width, **common),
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
    polynomial_order: int = 1,
) -> Optional[GroundCorridor]:
    """Build a geometrically checked corridor below the two elevated tapes."""
    paired_boundaries = _fit_paired_corridor_boundaries(
        left_points,
        right_points,
        minimum_lane_width,
        maximum_lane_width,
        minimum_longitudinal_span,
        maximum_fit_residual,
        polynomial_order,
    )
    if paired_boundaries is None:
        left = fit_ground_boundary(
            left_points, minimum_longitudinal_span, maximum_fit_residual,
            polynomial_order,
        )
        right = fit_ground_boundary(
            right_points, minimum_longitudinal_span, maximum_fit_residual,
            polynomial_order,
        )
    else:
        left, right = paired_boundaries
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
    center_slope = 0.5 * (
        left.slope_at(checked_lookahead)
        + right.slope_at(checked_lookahead)
    )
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
        center_curvature=float(
            (left.curvature + right.curvature)
            / math.pow(1.0 + center_slope * center_slope, 1.5)
        ),
    )


def smooth_ground_corridor(
    previous: Optional[GroundCorridor],
    current: GroundCorridor,
    current_weight: float,
) -> GroundCorridor:
    """Low-pass the guidance centerline without widening current bounds."""
    if previous is None:
        return current
    weight = float(np.clip(current_weight, 0.0, 1.0))

    def center_coefficients(corridor):
        return (
            0.5 * (
                corridor.left.curvature + corridor.right.curvature
            ),
            0.5 * (corridor.left.slope + corridor.right.slope),
            0.5 * (
                corridor.left.intercept + corridor.right.intercept
            ),
        )

    old = center_coefficients(previous)
    new = center_coefficients(current)
    curvature, slope, intercept = (
        (1.0 - weight) * old[index] + weight * new[index]
        for index in range(3)
    )
    half_width = 0.5 * current.minimum_width
    residual = max(current.left.residual, current.right.residual)
    left = GroundBoundary(
        slope=slope,
        intercept=intercept + half_width,
        x_min=current.left.x_min,
        x_max=current.left.x_max,
        residual=residual,
        curvature=curvature,
    )
    right = GroundBoundary(
        slope=slope,
        intercept=intercept - half_width,
        x_min=current.right.x_min,
        x_max=current.right.x_max,
        residual=residual,
        curvature=curvature,
    )
    lookahead = current.lookahead_x
    center_now = 0.5 * (left.y_at(0.0) + right.y_at(0.0))
    center_ahead = 0.5 * (
        left.y_at(lookahead) + right.y_at(lookahead)
    )
    center_slope = 0.5 * (
        left.slope_at(lookahead) + right.slope_at(lookahead)
    )
    return GroundCorridor(
        left=left,
        right=right,
        lookahead_x=lookahead,
        center_offset=float(0.35 * center_now + 0.65 * center_ahead),
        heading_error=float(math.atan(center_slope)),
        minimum_width=current.minimum_width,
        confidence=current.confidence,
        center_curvature=float(
            2.0 * curvature
            / math.pow(1.0 + center_slope * center_slope, 1.5)
        ),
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
    observed_start = max(corridor.left.x_min, corridor.right.x_min)
    mean_observed_slope = 0.5 * (
        corridor.left.slope_at(observed_start)
        + corridor.right.slope_at(observed_start)
    )
    forward_turn_tangent = (
        observed_start > float(footprint_front) + 0.05
        and abs(math.atan(mean_observed_slope)) > math.radians(8.0)
    )
    observed = np.ones(points_x.shape, dtype=bool)
    if (
        abs(corridor.left.curvature) > 1e-6
        or abs(corridor.right.curvature) > 1e-6
        or forward_turn_tangent
    ):
        # A forward camera cannot establish curved ribbon geometry beneath or
        # behind the body. Applying a curve, or a linear tangent fitted to a
        # not-yet-reached bend, can invent a tape crossing during a turn.
        # Parallel straight boundaries retain their reliable extrapolation.
        observed = points_x >= observed_start
        if not np.any(observed):
            return math.inf
    left_clearance = np.asarray([
        corridor.left.y_at(x) for x in points_x.ravel()
    ]).reshape(points_x.shape) - points_y
    right_clearance = points_y - np.asarray([
        corridor.right.y_at(x) for x in points_x.ravel()
    ]).reshape(points_x.shape)
    return float(min(
        np.min(left_clearance[observed]),
        np.min(right_clearance[observed]),
    ))


def sample_unicycle_trajectory(
    linear_x: float,
    angular_z: float,
    prediction_horizon: float,
    prediction_step: float = 0.10,
) -> np.ndarray:
    """Sample planar ``(x, y, yaw)`` poses for a constant velocity command."""
    if prediction_step <= 0.0:
        raise ValueError('prediction_step must be positive')
    samples = max(1, int(math.ceil(prediction_horizon / prediction_step)))
    times = np.linspace(0.0, max(float(prediction_horizon), 0.0), samples + 1)
    yaw = float(angular_z) * times
    if abs(angular_z) < 1e-6:
        pose_x = float(linear_x) * times
        pose_y = np.zeros_like(times)
    else:
        radius = float(linear_x) / float(angular_z)
        pose_x = radius * np.sin(yaw)
        pose_y = radius * (1.0 - np.cos(yaw))
    return np.column_stack((pose_x, pose_y, yaw))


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
    trajectory = sample_unicycle_trajectory(
        linear_x,
        angular_z,
        prediction_horizon,
        prediction_step,
    )
    for pose_x, pose_y, yaw in trajectory:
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


def guard_navigation_command(
    corridor: Optional[GroundCorridor],
    linear_x: float,
    angular_z: float,
    footprint_front: float = 0.45,
    footprint_rear: float = 0.45,
    footprint_half_width: float = 0.36,
    safety_margin: float = 0.18,
    prediction_horizon: float = 0.80,
    max_forward_speed: float = 0.10,
    max_angular_speed: float = 0.80,
    guidance_angular_z: Optional[float] = None,
    guidance_weight: float = 0.0,
    straight_cruise_speed: float = 0.0,
    straight_cruise_min_input_speed: float = 0.0,
    straight_cruise_max_angular_speed: float = 0.0,
    straight_cruise_max_curvature: float = 0.0,
    straight_cruise_max_heading_error: float = 0.0,
    straight_cruise_max_center_offset: float = 0.0,
) -> FollowCommand:
    """Fuse Nav2 with visual steering and reject a predicted tape crossing."""
    if corridor is None:
        return FollowCommand(0.0, 0.0, False, 'metric_boundaries_invalid')
    if linear_x < -1e-4:
        return FollowCommand(0.0, 0.0, False, 'reverse_outside_camera_view')
    bounded_linear = float(np.clip(linear_x, 0.0, max_forward_speed))
    bounded_angular = float(np.clip(
        angular_z, -max_angular_speed, max_angular_speed
    ))
    candidate_angular = [(bounded_angular, 'nav2_ribbon_guard')]
    if guidance_angular_z is not None and guidance_weight > 0.0:
        visual_angular = float(np.clip(
            guidance_angular_z, -max_angular_speed, max_angular_speed
        ))
        weight = float(np.clip(guidance_weight, 0.0, 1.0))
        blended = (1.0 - weight) * bounded_angular + weight * visual_angular
        candidate_angular = [(blended, 'nav2_vision_guided')]
        if not math.isclose(blended, visual_angular, abs_tol=1e-6):
            candidate_angular.append((
                visual_angular, 'nav2_vision_guided_recovery'
            ))
    for candidate, reason in candidate_angular:
        linear_candidates = [(bounded_linear, reason)]
        cruise_speed = float(np.clip(
            straight_cruise_speed, 0.0, max_forward_speed
        ))
        cruise_allowed = (
            cruise_speed > bounded_linear
            and bounded_linear >= max(0.0, straight_cruise_min_input_speed)
            and abs(candidate) <= max(
                0.0, straight_cruise_max_angular_speed
            )
            and abs(corridor.center_curvature) <= max(
                0.0, straight_cruise_max_curvature
            )
            and abs(corridor.heading_error) <= max(
                0.0, straight_cruise_max_heading_error
            )
            and abs(corridor.center_offset) <= max(
                0.0, straight_cruise_max_center_offset
            )
        )
        if cruise_allowed:
            linear_candidates.insert(0, (
                cruise_speed, 'nav2_straight_cruise'
            ))
        for candidate_linear, candidate_reason in linear_candidates:
            if command_stays_inside_corridor(
                corridor,
                candidate_linear,
                candidate,
                footprint_front,
                footprint_rear,
                footprint_half_width,
                safety_margin,
                prediction_horizon,
            ):
                return FollowCommand(
                    candidate_linear, candidate, True, candidate_reason
                )
    return FollowCommand(
        0.0, 0.0, False, 'nav2_command_leaves_ribbon_corridor'
    )


def compute_metric_follow_command(
    corridor: Optional[GroundCorridor],
    nominal_speed: float = 0.25,
    max_angular_speed: float = 0.8,
    lateral_gain: float = 0.65,
    heading_gain: float = 1.1,
    curvature_gain: float = 0.8,
    minimum_confidence: float = 0.12,
    footprint_front: float = 0.45,
    footprint_rear: float = 0.45,
    footprint_half_width: float = 0.36,
    boundary_safety_margin: float = 0.18,
    boundary_slow_clearance: float = 0.35,
    prediction_horizon: float = 0.80,
    minimum_tracking_speed: float = 0.20,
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

    centering_room = max(
        0.10,
        0.5 * corridor.minimum_width
        - footprint_half_width - boundary_safety_margin,
    )
    alignment_scale = float(np.clip(
        1.0 - abs(corridor.center_offset) / centering_room,
        0.0,
        1.0,
    ))
    nominal_angular = float(np.clip(
        lateral_gain * corridor.center_offset
        + alignment_scale * (
            heading_gain * corridor.heading_error
            + curvature_gain * max(nominal_speed, 0.0)
            * corridor.center_curvature
        ),
        -max_angular_speed,
        max_angular_speed,
    ))
    clearance_scale = float(np.clip(
        (current_clearance - boundary_safety_margin)
        / max(boundary_slow_clearance, 1e-6),
        0.0,
        1.0,
    ))
    curvature_scale = float(np.clip(
        1.0 / (1.0 + 2.0 * abs(corridor.center_curvature)),
        0.40,
        1.0,
    ))
    recovery_angular = float(np.clip(
        lateral_gain * corridor.center_offset,
        -max_angular_speed,
        max_angular_speed,
    ))
    angular_candidates = (
        (nominal_angular, 'tracking_metric_corridor'),
        (recovery_angular, 'metric_corridor_recovery'),
        (0.0, 'metric_corridor_recovery'),
    )
    maximum_speed = max(0.0, nominal_speed)
    minimum_speed = float(np.clip(
        minimum_tracking_speed, 0.0, maximum_speed
    ))
    tried = []
    for angular, reason in angular_candidates:
        if any(abs(angular - previous) < 1e-6 for previous in tried):
            continue
        tried.append(angular)
        steering_scale = float(np.clip(
            1.0 - abs(angular) / max(max_angular_speed, 1e-6),
            0.25,
            1.0,
        ))
        speed = (
            maximum_speed
            * clearance_scale * steering_scale * curvature_scale
        )
        tried_speeds = []
        for scale in (1.0, 0.75, 0.50, 0.25):
            candidate_speed = max(minimum_speed, speed * scale)
            if any(
                abs(candidate_speed - previous) < 1e-6
                for previous in tried_speeds
            ):
                continue
            tried_speeds.append(candidate_speed)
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
                    candidate_speed, angular, True, reason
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


def terrain_trajectory_status(
    costs: np.ndarray,
    resolution: float,
    origin_x: float,
    origin_y: float,
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    linear_x: float,
    angular_z: float,
    stop_distance: float,
    footprint_front: float,
    footprint_rear: float,
    footprint_half_width: float,
    maximum_cost: int = 70,
    rotation_horizon: float = 0.80,
    allow_initial_occupied: bool = False,
) -> str:
    """Classify a command sweep as clear, unknown, or blocked."""
    costs = np.asarray(costs)
    if costs.ndim != 2 or resolution <= 0.0:
        return 'unknown'

    front = max(0.0, float(footprint_front))
    rear = max(0.0, float(footprint_rear))
    half_width = max(0.0, float(footprint_half_width))
    speed = max(0.0, float(linear_x))
    center_distance = max(0.0, float(stop_distance) - front)
    if speed > 1e-4:
        duration = center_distance / speed
    else:
        duration = max(0.0, float(rotation_horizon))
    yaw_change = abs(float(angular_z)) * duration
    samples = max(
        1,
        int(math.ceil(center_distance / max(0.5 * resolution, 0.025))),
        int(math.ceil(yaw_change / math.radians(4.0))),
    )
    times = np.linspace(0.0, duration, samples + 1)
    yaw = float(angular_z) * times
    if speed <= 1e-4:
        pose_x = np.zeros_like(times)
        pose_y = np.zeros_like(times)
    elif abs(angular_z) < 1e-6:
        pose_x = speed * times
        pose_y = np.zeros_like(times)
    else:
        radius = speed / float(angular_z)
        pose_x = radius * np.sin(yaw)
        pose_y = radius * (1.0 - np.cos(yaw))

    longitudinal = np.arange(-rear, front + resolution, resolution)
    lateral = np.arange(
        -half_width, half_width + resolution, resolution
    )
    local_x, local_y = np.meshgrid(longitudinal, lateral, indexing='xy')
    saw_unknown = False
    initial_occupied = set()
    for sample_index, (path_x, path_y, path_yaw) in enumerate(zip(
        pose_x, pose_y, yaw
    )):
        heading = robot_yaw + float(path_yaw)
        cosine = math.cos(heading)
        sine = math.sin(heading)
        center_x = (
            robot_x + math.cos(robot_yaw) * float(path_x)
            - math.sin(robot_yaw) * float(path_y)
        )
        center_y = (
            robot_y + math.sin(robot_yaw) * float(path_x)
            + math.cos(robot_yaw) * float(path_y)
        )
        world_x = center_x + cosine * local_x - sine * local_y
        world_y = center_y + sine * local_x + cosine * local_y
        columns = np.floor(
            (world_x - origin_x) / resolution
        ).astype(np.int64)
        rows = np.floor((world_y - origin_y) / resolution).astype(np.int64)
        valid = (
            (rows >= 0) & (rows < costs.shape[0])
            & (columns >= 0) & (columns < costs.shape[1])
        )
        if not np.all(valid):
            saw_unknown = True
        sampled = costs[rows[valid], columns[valid]]
        blocked = sampled >= maximum_cost
        if np.any(blocked):
            flat_cells = (
                rows[valid][blocked] * costs.shape[1]
                + columns[valid][blocked]
            )
            if sample_index == 0 and allow_initial_occupied:
                initial_occupied.update(int(cell) for cell in flat_cells)
            elif any(
                int(cell) not in initial_occupied for cell in flat_cells
            ):
                return 'blocked'
        if np.any(sampled < 0):
            saw_unknown = True
    return 'unknown' if saw_unknown else 'clear'


def terrain_trajectory_is_clear(
    costs: np.ndarray,
    resolution: float,
    origin_x: float,
    origin_y: float,
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    linear_x: float,
    angular_z: float,
    stop_distance: float,
    footprint_front: float,
    footprint_rear: float,
    footprint_half_width: float,
    maximum_cost: int = 70,
    rotation_horizon: float = 0.80,
    allow_initial_occupied: bool = False,
) -> bool:
    """Return whether the complete command arc is observed and traversable."""
    return terrain_trajectory_status(
        costs,
        resolution,
        origin_x,
        origin_y,
        robot_x,
        robot_y,
        robot_yaw,
        linear_x,
        angular_z,
        stop_distance,
        footprint_front,
        footprint_rear,
        footprint_half_width,
        maximum_cost,
        rotation_horizon,
        allow_initial_occupied,
    ) == 'clear'
