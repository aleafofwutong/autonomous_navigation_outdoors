import math

import cv2
import numpy as np

from fastlio_terrain_navigation.red_boundary_core import (
    BoundaryLine,
    GroundBoundary,
    GroundCorridor,
    LaneObservation,
    RedBoundaryConfig,
    build_ground_corridor,
    command_stays_inside_corridor,
    compute_follow_command,
    compute_metric_follow_command,
    detect_red_boundaries,
    project_pixels_to_ribbon_ground,
    terrain_corridor_is_clear,
)


def corridor_image(offset=0, missing=None):
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    if missing != 'left':
        cv2.line(
            image, (150 + offset, 460), (292 + offset, 100),
            (0, 0, 255), 9,
        )
    if missing != 'right':
        cv2.line(
            image, (490 + offset, 460), (348 + offset, 100),
            (0, 0, 255), 9,
        )
    return image


def observation_with_margins(left_margin, right_margin):
    return LaneObservation(
        left=BoundaryLine(0.0, 100.0, 50.0, 450.0, 400.0),
        right=BoundaryLine(0.0, 540.0, 50.0, 450.0, 400.0),
        image_width=640,
        image_height=480,
        lookahead_y=264.0,
        near_y=422.4,
        center_error=0.0,
        heading_error=0.0,
        near_left_fraction=left_margin,
        near_right_fraction=right_margin,
        lane_width_fraction=0.69,
        confidence=0.9,
    )


def elevated_ribbon_image():
    """Render two 4 cm tapes at z=1.2 m for a camera at z=0.65 m."""
    width, height = 640, 480
    fx = fy = 500.0
    cx, cy = 320.0, 240.0
    image = np.zeros((height, width, 3), dtype=np.uint8)
    longitudinal = np.linspace(1.3, 8.0, 80)
    for lateral in (0.8, -0.8):
        polygon = []
        for ribbon_z, samples in (
            (1.18, longitudinal), (1.22, longitudinal[::-1])
        ):
            for forward in samples:
                polygon.append((
                    int(round(cx - fx * lateral / forward)),
                    int(round(cy - fy * (ribbon_z - 0.65) / forward)),
                ))
        cv2.fillPoly(
            image, [np.asarray(polygon, dtype=np.int32)], (0, 0, 255)
        )
    return image, (fx, fy, cx, cy)


def straight_ground_corridor(left_y=1.0, right_y=-1.0):
    return GroundCorridor(
        left=GroundBoundary(0.0, left_y, 0.5, 6.0, 0.01),
        right=GroundBoundary(0.0, right_y, 0.5, 6.0, 0.01),
        lookahead_x=1.5,
        center_offset=0.5 * (left_y + right_y),
        heading_error=0.0,
        minimum_width=left_y - right_y,
        confidence=0.9,
    )


def test_classical_detector_finds_centered_red_ribbons():
    mask, observation = detect_red_boundaries(corridor_image())

    assert np.count_nonzero(mask) > 1000
    assert observation is not None
    assert abs(observation.center_error) < 0.08
    assert observation.lane_width_fraction > 0.25
    command = compute_follow_command(observation)
    assert command.safe
    assert command.linear_x > 0.0
    assert abs(command.angular_z) < 0.1


def test_visual_servo_turns_toward_shifted_corridor():
    _, observation = detect_red_boundaries(corridor_image(offset=70))

    assert observation is not None
    command = compute_follow_command(observation)
    assert command.angular_z < 0.0


def test_missing_boundary_is_fail_closed():
    _, observation = detect_red_boundaries(corridor_image(missing='right'))

    assert observation is None
    command = compute_follow_command(observation)
    assert not command.safe
    assert command.linear_x == 0.0
    assert command.angular_z == 0.0


def test_near_edge_stops_translation_and_turns_inward():
    close_to_left = compute_follow_command(
        observation_with_margins(0.10, 0.90)
    )
    close_to_right = compute_follow_command(
        observation_with_margins(0.90, 0.10)
    )

    assert close_to_left.safe
    assert close_to_left.linear_x == 0.0
    assert close_to_left.angular_z < 0.0
    assert close_to_right.safe
    assert close_to_right.linear_x == 0.0
    assert close_to_right.angular_z > 0.0


def test_known_ribbon_height_projects_to_ground_boundary():
    # A pixel above the optical center sees a 1.2 m ribbon from a 0.6 m-high
    # level camera. With fx=fy=500 and a 60 px elevation, it is 5 m ahead.
    points = project_pixels_to_ribbon_ground(
        np.array(((320.0, 180.0),)),
        (500.0, 500.0, 320.0, 240.0),
        (0.0, 0.0, 0.6),
        1.2,
    )

    assert points.shape == (1, 3)
    assert math.isclose(points[0, 0], 5.0, abs_tol=1e-5)
    assert math.isclose(points[0, 1], 0.0, abs_tol=1e-5)
    assert points[0, 2] == 0.0


def test_terrain_guard_rejects_unknown_and_lethal_cells():
    costs = np.zeros((30, 30), dtype=np.int16)
    arguments = (costs, 0.1, -1.5, -1.5, 0.0, 0.0, 0.0, 0.8, 0.4)
    assert terrain_corridor_is_clear(*arguments)

    costs[15, 20] = 100
    assert not terrain_corridor_is_clear(*arguments)
    costs[15, 20] = -1
    assert not terrain_corridor_is_clear(*arguments)


def test_horizontal_red_decoration_is_not_a_road_boundary():
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.line(image, (30, 240), (610, 240), (0, 0, 255), 10)

    _, observation = detect_red_boundaries(
        image, RedBoundaryConfig(min_vertical_span_fraction=0.08)
    )
    assert observation is None


def test_elevated_four_centimeter_ribbons_form_metric_corridor():
    image, intrinsics = elevated_ribbon_image()
    _, observation = detect_red_boundaries(image)

    assert observation is not None
    left_points = project_pixels_to_ribbon_ground(
        observation.left.sample_pixels(48),
        intrinsics,
        (0.0, 0.0, 0.65),
        1.20,
        maximum_forward_distance=12.0,
    )
    right_points = project_pixels_to_ribbon_ground(
        observation.right.sample_pixels(48),
        intrinsics,
        (0.0, 0.0, 0.65),
        1.20,
        maximum_forward_distance=12.0,
    )
    corridor = build_ground_corridor(
        left_points, right_points, observation.confidence
    )

    assert corridor is not None
    assert corridor.left.y_at(0.0) > 0.7
    assert corridor.right.y_at(0.0) < -0.7
    command = compute_metric_follow_command(corridor)
    assert command.safe
    assert command.linear_x > 0.0
    assert abs(command.angular_z) < 0.1


def test_metric_controller_stops_before_inflated_body_reaches_tape():
    corridor = straight_ground_corridor(left_y=0.50, right_y=-1.10)

    command = compute_metric_follow_command(
        corridor,
        footprint_half_width=0.36,
        boundary_safety_margin=0.18,
    )

    assert not command.safe
    assert command.reason == 'boundary_clearance_stop'
    assert command.linear_x == 0.0
    assert command.angular_z == 0.0


def test_predictive_sweep_rejects_command_that_would_cross_boundary():
    corridor = straight_ground_corridor()

    assert command_stays_inside_corridor(
        corridor, 0.25, 0.0, 0.45, 0.45, 0.36, 0.18, 0.8
    )
    assert not command_stays_inside_corridor(
        corridor, 0.40, 1.5, 0.45, 0.45, 0.36, 0.18, 1.2
    )


def test_metric_corridor_rejects_swapped_boundaries():
    forward = np.linspace(0.5, 4.0, 20)
    physical_left = np.column_stack((
        forward, np.full(forward.shape, 0.8), np.zeros(forward.shape)
    ))
    physical_right = np.column_stack((
        forward, np.full(forward.shape, -0.8), np.zeros(forward.shape)
    ))

    assert build_ground_corridor(
        physical_right, physical_left, image_confidence=0.9
    ) is None
