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
    extract_metric_boundary_points,
    extract_width_ranged_ribbon_tracks,
    filter_ribbon_components,
    guard_navigation_command,
    infer_metric_boundary_pair_from_single_track,
    project_base_points_to_pixels,
    project_pixels_to_ribbon_ground,
    sample_ground_centerline,
    red_mask_bgr,
    sample_unicycle_trajectory,
    smooth_ground_corridor,
    terrain_corridor_is_clear,
    terrain_trajectory_is_clear,
    terrain_trajectory_status,
    transform_planar_ground_points,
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


def test_base_point_projection_inverts_camera_ray_geometry():
    intrinsics = (500.0, 510.0, 320.0, 240.0)
    camera_position = (0.3, -0.1, 0.65)
    camera_roll = math.radians(3.0)
    camera_pitch = math.radians(-10.0)
    camera_yaw = math.radians(7.0)
    ribbon_points = np.array((
        (3.0, 0.8, 1.2),
        (5.0, -0.7, 1.2),
    ))

    pixels = project_base_points_to_pixels(
        ribbon_points,
        intrinsics,
        camera_position,
        camera_roll,
        camera_pitch,
        camera_yaw,
    )
    recovered = project_pixels_to_ribbon_ground(
        pixels,
        intrinsics,
        camera_position,
        ribbon_height=1.2,
        camera_roll=camera_roll,
        camera_pitch_down=camera_pitch,
        camera_yaw=camera_yaw,
    )

    assert pixels.shape == (2, 2)
    assert recovered.shape == (2, 3)
    assert np.allclose(recovered[:, :2], ribbon_points[:, :2], atol=1e-5)


def test_base_point_projection_rejects_points_behind_camera():
    pixels = project_base_points_to_pixels(
        np.array(((-1.0, 0.0, 0.0),)),
        (500.0, 500.0, 320.0, 240.0),
        (0.0, 0.0, 0.6),
    )

    assert pixels.shape == (0, 2)


def test_unicycle_samples_match_straight_and_turning_motion():
    straight = sample_unicycle_trajectory(0.5, 0.0, 2.0, 0.5)
    turning = sample_unicycle_trajectory(0.5, 0.5, 1.0, 0.25)

    assert np.allclose(straight[-1], (1.0, 0.0, 0.0))
    assert np.allclose(
        turning[-1],
        (math.sin(0.5), 1.0 - math.cos(0.5), 0.5),
    )


def test_nav2_guard_clamps_forward_speed_inside_corridor():
    command = guard_navigation_command(
        straight_ground_corridor(), 0.5, 0.05, max_forward_speed=0.10
    )

    assert command.safe
    assert command.reason == 'nav2_ribbon_guard'
    assert command.linear_x == 0.10
    assert command.angular_z == 0.05


def test_nav2_guard_blends_visual_centering_before_corridor_check():
    command = guard_navigation_command(
        straight_ground_corridor(),
        linear_x=0.20,
        angular_z=-0.40,
        max_forward_speed=0.30,
        guidance_angular_z=0.20,
        guidance_weight=0.75,
    )

    assert command.safe
    assert command.reason == 'nav2_vision_guided'
    assert math.isclose(command.linear_x, 0.20)
    assert math.isclose(command.angular_z, 0.05, abs_tol=1e-9)


def test_nav2_guard_reaches_straight_cruise_speed_only_on_straights():
    kwargs = {
        'max_forward_speed': 1.0,
        'straight_cruise_speed': 1.0,
        'straight_cruise_min_input_speed': 0.60,
        'straight_cruise_max_angular_speed': 0.10,
        'straight_cruise_max_curvature': 0.08,
        'straight_cruise_max_heading_error': 0.08,
        'straight_cruise_max_center_offset': 0.10,
    }

    straight = guard_navigation_command(
        straight_ground_corridor(), 0.75, 0.05, **kwargs
    )
    turning = guard_navigation_command(
        straight_ground_corridor(), 0.75, 0.20, **kwargs
    )
    approaching_goal = guard_navigation_command(
        straight_ground_corridor(), 0.30, 0.0, **kwargs
    )

    assert straight.safe
    assert straight.reason == 'nav2_straight_cruise'
    assert straight.linear_x == 1.0
    assert turning.safe
    assert turning.linear_x == 0.75
    assert approaching_goal.safe
    assert approaching_goal.linear_x == 0.30


def test_nav2_guard_falls_back_when_cruise_sweep_is_unsafe():
    corridor = straight_ground_corridor(left_y=0.65, right_y=-0.65)

    command = guard_navigation_command(
        corridor,
        0.60,
        0.10,
        max_forward_speed=1.0,
        straight_cruise_speed=1.0,
        straight_cruise_min_input_speed=0.60,
        straight_cruise_max_angular_speed=0.10,
        straight_cruise_max_curvature=0.08,
        straight_cruise_max_heading_error=0.08,
        straight_cruise_max_center_offset=0.10,
        prediction_horizon=1.25,
    )

    assert command.safe
    assert command.reason == 'nav2_ribbon_guard'
    assert command.linear_x == 0.60


def test_nav2_guard_does_not_cruise_toward_visible_bend():
    corridor = GroundCorridor(
        left=GroundBoundary(0.10, 1.0, 0.5, 5.0, 0.01),
        right=GroundBoundary(0.10, -1.0, 0.5, 5.0, 0.01),
        lookahead_x=1.5,
        center_offset=0.16,
        heading_error=0.10,
        minimum_width=2.0,
        confidence=0.9,
        center_curvature=0.04,
    )

    command = guard_navigation_command(
        corridor,
        0.75,
        0.04,
        max_forward_speed=1.0,
        straight_cruise_speed=1.0,
        straight_cruise_min_input_speed=0.60,
        straight_cruise_max_angular_speed=0.06,
        straight_cruise_max_curvature=0.05,
        straight_cruise_max_heading_error=0.08,
        straight_cruise_max_center_offset=0.10,
    )

    assert command.safe
    assert command.reason == 'nav2_ribbon_guard'
    assert command.linear_x == 0.75


def test_nav2_guard_allows_incremental_in_place_bend_alignment():
    corridor = GroundCorridor(
        left=GroundBoundary(0.30, 0.85, 0.4, 3.0, 0.01),
        right=GroundBoundary(0.30, -0.85, 0.4, 3.0, 0.01),
        lookahead_x=1.5,
        center_offset=0.0,
        heading_error=0.29,
        minimum_width=1.7,
        confidence=0.9,
    )

    command = guard_navigation_command(
        corridor,
        0.0,
        0.35,
        max_forward_speed=1.0,
        max_angular_speed=0.35,
        prediction_horizon=0.35,
    )

    assert command.safe
    assert command.linear_x == 0.0
    assert command.angular_z == 0.35


def test_pure_visual_rotation_can_override_opposing_nav2_turn():
    command = guard_navigation_command(
        straight_ground_corridor(),
        0.0,
        -0.35,
        max_forward_speed=1.0,
        max_angular_speed=0.35,
        prediction_horizon=0.35,
        guidance_angular_z=0.25,
        guidance_weight=1.0,
    )

    assert command.safe
    assert command.reason == 'nav2_vision_guided'
    assert command.linear_x == 0.0
    assert command.angular_z == 0.25


def test_nav2_guard_rejects_reverse_and_boundary_crossing():
    corridor = straight_ground_corridor(left_y=0.65, right_y=-0.65)

    reverse = guard_navigation_command(corridor, -0.05, 0.0)
    crossing = guard_navigation_command(
        corridor, 0.10, 0.8, prediction_horizon=2.0
    )

    assert not reverse.safe
    assert reverse.reason == 'reverse_outside_camera_view'
    assert not crossing.safe
    assert crossing.reason == 'nav2_command_leaves_ribbon_corridor'


def test_corridor_smoothing_damps_centerline_without_widening_lane():
    previous = straight_ground_corridor(left_y=0.6, right_y=-1.4)
    current = straight_ground_corridor(left_y=1.4, right_y=-0.6)
    current = GroundCorridor(
        left=current.left,
        right=current.right,
        lookahead_x=current.lookahead_x,
        center_offset=current.center_offset,
        heading_error=current.heading_error,
        minimum_width=1.6,
        confidence=0.72,
    )

    smoothed = smooth_ground_corridor(previous, current, 0.25)

    center_at_robot = 0.5 * (
        smoothed.left.y_at(0.0) + smoothed.right.y_at(0.0)
    )
    assert math.isclose(center_at_robot, -0.2, abs_tol=1e-6)
    assert math.isclose(
        smoothed.left.y_at(0.0) - smoothed.right.y_at(0.0),
        1.6,
        abs_tol=1e-6,
    )
    assert smoothed.minimum_width == current.minimum_width
    assert smoothed.confidence == current.confidence


def test_planar_ground_point_transform_round_trip():
    local = np.array(((1.2, -0.7, 0.0), (-0.4, 0.9, 0.0)))
    pose = (3.0, -2.0, math.radians(35.0))

    world = transform_planar_ground_points(local, pose)
    recovered = transform_planar_ground_points(world, pose, inverse=True)

    assert np.allclose(recovered, local, atol=1e-6)


def test_terrain_guard_rejects_unknown_and_lethal_cells():
    costs = np.zeros((30, 30), dtype=np.int16)
    arguments = (costs, 0.1, -1.5, -1.5, 0.0, 0.0, 0.0, 0.8, 0.4)
    assert terrain_corridor_is_clear(*arguments)

    costs[15, 20] = 100
    assert not terrain_corridor_is_clear(*arguments)
    costs[15, 20] = -1
    assert not terrain_corridor_is_clear(*arguments)


def test_terrain_guard_checks_turning_sweep_instead_of_straight_box():
    costs = np.zeros((80, 80), dtype=np.int16)
    resolution = 0.05
    origin = -2.0
    obstacle_column = int(math.floor((0.78 - origin) / resolution))
    obstacle_row = int(math.floor((0.40 - origin) / resolution))
    costs[obstacle_row, obstacle_column] = 100

    assert not terrain_corridor_is_clear(
        costs, resolution, origin, origin,
        0.0, 0.0, 0.0, 0.80, 0.42,
    )
    assert terrain_trajectory_is_clear(
        costs,
        resolution,
        origin,
        origin,
        0.0,
        0.0,
        0.0,
        0.20,
        -0.60,
        0.80,
        0.45,
        0.45,
        0.36,
    )


def test_terrain_trajectory_distinguishes_unknown_from_obstacle():
    costs = np.zeros((40, 40), dtype=np.int16)
    arguments = (
        costs, 0.1, -2.0, -2.0, 0.0, 0.0, 0.0,
        0.2, 0.0, 0.8, 0.45, 0.45, 0.36,
    )
    assert terrain_trajectory_status(*arguments) == 'clear'

    costs[20, 27] = -1
    assert terrain_trajectory_status(*arguments) == 'unknown'

    costs[20, 27] = 100
    assert terrain_trajectory_status(*arguments) == 'blocked'


def test_rotation_may_reuse_but_not_expand_initial_occupied_cells():
    costs = np.zeros((80, 80), dtype=np.int16)
    resolution = 0.05
    origin = -2.0
    row = int(math.floor((0.0 - origin) / resolution))
    column = int(math.floor((0.40 - origin) / resolution))
    costs[row, column] = 100
    arguments = (
        costs, resolution, origin, origin, 0.0, 0.0, 0.0,
        0.0, 0.20, 0.80, 0.45, 0.45, 0.36, 70, 0.10,
    )

    assert terrain_trajectory_status(*arguments) == 'blocked'
    assert terrain_trajectory_status(
        *arguments, allow_initial_occupied=True
    ) == 'clear'


def test_horizontal_red_decoration_is_not_a_road_boundary():
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.line(image, (30, 240), (610, 240), (0, 0, 255), 10)

    _, observation = detect_red_boundaries(
        image, RedBoundaryConfig(min_vertical_span_fraction=0.08)
    )
    assert observation is None


def test_compact_red_objects_do_not_form_a_false_ribbon_corridor():
    image = np.zeros((360, 640, 3), dtype=np.uint8)
    cv2.line(image, (326, 210), (639, 300), (0, 0, 255), 20)
    cv2.rectangle(image, (239, 213), (269, 312), (0, 0, 255), -1)
    cv2.ellipse(
        image, (300, 300), (18, 8), 0.0, 0.0, 180.0,
        (0, 0, 255), -1,
    )

    mask, observation = detect_red_boundaries(image)
    tracks = extract_width_ranged_ribbon_tracks(
        mask,
        (320.0, 320.0, 320.0, 180.0),
        ribbon_width=0.04,
        minimum_component_aspect_ratio=7.0,
    )

    assert observation is None
    assert np.count_nonzero(mask[213:313, 239:270]) == 0
    assert len(tracks) == 1


def test_one_diagonal_tape_cannot_supply_both_corridor_edges():
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.line(image, (90, 450), (550, 50), (0, 0, 255), 22)

    mask, observation = detect_red_boundaries(image)

    assert np.count_nonzero(mask) > 5000
    assert observation is None


def test_ribbon_component_filter_keeps_long_thin_tape_only():
    mask = np.zeros((360, 640), dtype=np.uint8)
    cv2.line(mask, (30, 240), (610, 285), 255, 12)
    cv2.rectangle(mask, (250, 50), (295, 200), 255, -1)

    filtered = filter_ribbon_components(mask)

    assert np.count_nonzero(filtered[:, 20:620]) > 3000
    assert np.count_nonzero(filtered[50:200, 250:295]) == 0


def test_single_four_centimetre_tape_is_available_to_semantic_map():
    mask = np.zeros((480, 640), dtype=np.uint8)
    cv2.line(mask, (80, 300), (560, 300), 255, 20)

    tracks = extract_width_ranged_ribbon_tracks(
        mask,
        (400.0, 400.0, 320.0, 240.0),
        ribbon_width=0.04,
        minimum_component_span_fraction=0.10,
    )

    assert len(tracks) == 1
    assert tracks[0].shape[0] >= 4
    assert np.all((tracks[0][:, 0] > 0.5) & (tracks[0][:, 0] < 1.2))
    assert np.ptp(tracks[0][:, 1]) > 0.5


def test_compact_red_lamp_is_not_added_to_semantic_map():
    mask = np.zeros((480, 640), dtype=np.uint8)
    cv2.circle(mask, (320, 220), 45, 255, -1)

    tracks = extract_width_ranged_ribbon_tracks(
        mask,
        (400.0, 400.0, 320.0, 240.0),
        ribbon_width=0.04,
    )

    assert tracks == []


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


def test_metric_controller_keeps_safe_motion_above_minimum_speed():
    corridor = straight_ground_corridor()

    command = compute_metric_follow_command(
        corridor,
        nominal_speed=0.30,
        minimum_tracking_speed=0.20,
        boundary_slow_clearance=10.0,
    )

    assert command.safe
    assert math.isclose(command.linear_x, 0.20, abs_tol=1e-9)


def test_predictive_sweep_rejects_command_that_would_cross_boundary():
    corridor = straight_ground_corridor()

    assert command_stays_inside_corridor(
        corridor, 0.25, 0.0, 0.45, 0.45, 0.36, 0.18, 0.8
    )
    assert not command_stays_inside_corridor(
        corridor, 0.40, 1.5, 0.45, 0.45, 0.36, 0.18, 1.2
    )


def test_metric_controller_recovers_inward_when_curve_turn_is_unsafe():
    corridor = GroundCorridor(
        left=GroundBoundary(
            -0.2658, 0.6343, 0.1368, 2.1021, 0.0289, 0.1991
        ),
        right=GroundBoundary(
            -0.2658, -1.3022, 0.1368, 2.1021, 0.0289, 0.1991
        ),
        lookahead_x=1.5,
        center_offset=-0.0500,
        heading_error=0.3200,
        minimum_width=1.9365,
        confidence=0.78,
        center_curvature=0.3405,
    )

    command = compute_metric_follow_command(
        corridor,
        nominal_speed=0.30,
        lateral_gain=0.45,
        heading_gain=0.55,
        curvature_gain=0.70,
        boundary_safety_margin=0.18,
    )

    assert command.safe
    assert command.reason == 'metric_corridor_recovery'
    assert command.linear_x > 0.0
    assert command.angular_z < 0.0
    assert command_stays_inside_corridor(
        corridor,
        command.linear_x,
        command.angular_z,
        0.45,
        0.45,
        0.36,
        0.18,
        0.80,
    )


def test_forward_curve_fit_does_not_shift_blind_area_into_ribbon():
    # Regression from the Gazebo turn: the first observed samples are one metre
    # ahead. Extrapolating the x=1 tangent to the body produced only 0.143 m of
    # apparent clearance and stopped a centered robot despite the 2 m corridor.
    corridor = GroundCorridor(
        left=GroundBoundary(
            slope=-0.053,
            intercept=0.705,
            x_min=1.0,
            x_max=2.35,
            residual=0.02,
            curvature=0.119,
        ),
        right=GroundBoundary(
            slope=-0.053,
            intercept=-1.295,
            x_min=1.0,
            x_max=2.35,
            residual=0.02,
            curvature=0.119,
        ),
        lookahead_x=1.5,
        center_offset=-0.214,
        heading_error=0.296,
        minimum_width=2.0,
        confidence=0.8,
        center_curvature=0.119,
    )

    command = compute_metric_follow_command(
        corridor,
        nominal_speed=0.30,
        boundary_safety_margin=0.18,
    )

    assert command.safe
    assert command.linear_x > 0.0


def test_forward_curve_ignores_unobserved_rear_footprint():
    # Regression from the Gazebo corner: the curved fit starts 0.44 m ahead,
    # so none of the current body is supported by the camera observation.
    corridor = GroundCorridor(
        left=GroundBoundary(
            slope=0.270,
            intercept=0.622,
            x_min=0.44,
            x_max=2.17,
            residual=0.02,
            curvature=0.032,
        ),
        right=GroundBoundary(
            slope=0.270,
            intercept=-1.378,
            x_min=0.44,
            x_max=2.17,
            residual=0.02,
            curvature=0.032,
        ),
        lookahead_x=1.5,
        center_offset=-0.069,
        heading_error=0.350,
        minimum_width=2.0,
        confidence=0.8,
        center_curvature=0.058,
    )

    command = compute_metric_follow_command(
        corridor,
        nominal_speed=0.30,
        boundary_safety_margin=0.18,
    )

    assert command.safe
    assert command.linear_x > 0.0


def test_forward_curve_still_rejects_close_observed_boundary():
    corridor = GroundCorridor(
        left=GroundBoundary(
            slope=0.0,
            intercept=0.50,
            x_min=0.40,
            x_max=2.0,
            residual=0.01,
            curvature=0.02,
        ),
        right=GroundBoundary(
            slope=0.0,
            intercept=-1.10,
            x_min=0.40,
            x_max=2.0,
            residual=0.01,
            curvature=0.02,
        ),
        lookahead_x=1.2,
        center_offset=-0.30,
        heading_error=0.0,
        minimum_width=1.60,
        confidence=0.8,
        center_curvature=0.04,
    )

    command = compute_metric_follow_command(
        corridor,
        nominal_speed=0.30,
        footprint_front=0.45,
        footprint_half_width=0.36,
        boundary_safety_margin=0.18,
    )

    assert not command.safe
    assert command.reason == 'boundary_clearance_stop'


def test_forward_linear_turn_tangent_does_not_shift_blind_body_area():
    # A sparsely observed bend can be reduced to a line. Its slope is a turn
    # tangent, not evidence that the same line continues underneath the body.
    corridor = GroundCorridor(
        left=GroundBoundary(0.543, 0.483, 0.94, 2.03, 0.03),
        right=GroundBoundary(0.543, -1.462, 0.94, 2.03, 0.03),
        lookahead_x=1.5,
        center_offset=0.041,
        heading_error=0.498,
        minimum_width=1.945,
        confidence=0.8,
    )

    command = compute_metric_follow_command(
        corridor,
        nominal_speed=0.30,
        boundary_safety_margin=0.18,
    )

    assert command.safe
    assert command.linear_x > 0.0


def test_gentle_forward_turn_tangent_does_not_cross_blind_body_area():
    # At higher speed the bend first appears just beyond the front footprint.
    # Its 13-degree tangent must not be extrapolated underneath the robot.
    corridor = GroundCorridor(
        left=GroundBoundary(0.242, 0.583, 0.55, 1.85, 0.03),
        right=GroundBoundary(0.242, -1.345, 0.55, 1.85, 0.03),
        lookahead_x=1.5,
        center_offset=-0.145,
        heading_error=0.237,
        minimum_width=1.927,
        confidence=0.8,
    )

    command = compute_metric_follow_command(
        corridor,
        nominal_speed=0.30,
        boundary_safety_margin=0.18,
    )

    assert command.safe
    assert command.linear_x > 0.0


def test_predictive_curve_sweep_ignores_only_unobserved_samples():
    corridor = GroundCorridor(
        left=GroundBoundary(0.0, 1.0, 0.4, 3.0, 0.01, 0.02),
        right=GroundBoundary(0.0, -1.0, 0.4, 3.0, 0.01, 0.02),
        lookahead_x=1.5,
        center_offset=0.0,
        heading_error=0.0,
        minimum_width=2.0,
        confidence=0.9,
        center_curvature=0.04,
    )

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


def test_inverse_perspective_histogram_follows_curved_ribbons():
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    fx = fy = 500.0
    cx, cy = 320.0, 240.0
    camera_height = 0.80
    for radius in (3.0, 5.0):
        pixels = []
        for angle in np.linspace(-math.pi / 2.0, -0.15, 120):
            forward = 1.3 + radius * math.cos(angle)
            lateral = 4.0 + radius * math.sin(angle)
            pixels.append((
                int(round(cx - fx * lateral / forward)),
                int(round(
                    cy - fy * (1.20 - camera_height) / forward
                )),
            ))
        cv2.polylines(
            image,
            [np.asarray(pixels, dtype=np.int32)],
            False,
            (0, 0, 255),
            7,
        )
    mask = red_mask_bgr(image, RedBoundaryConfig())
    left_points, right_points = extract_metric_boundary_points(
        mask,
        (fx, fy, cx, cy),
        (0.0, 0.0, camera_height),
        1.20,
        maximum_forward_distance=8.0,
    )
    corridor = build_ground_corridor(
        left_points,
        right_points,
        image_confidence=1.0,
        maximum_near_extrapolation=2.0,
        maximum_fit_residual=0.20,
        polynomial_order=2,
    )

    assert left_points.shape[0] >= 10
    assert right_points.shape[0] >= 10
    assert corridor is not None
    assert corridor.left.curvature > 0.0
    assert corridor.right.curvature > 0.0
    command = compute_metric_follow_command(corridor)
    assert command.safe
    assert command.linear_x > 0.0
    assert command.angular_z > 0.0


def test_single_right_ribbon_recovers_hidden_edge_from_known_width():
    image = np.zeros((480, 640), dtype=np.uint8)
    intrinsics = (185.0, 185.0, 320.0, 240.0)
    camera_position = (0.62, 0.0, 0.80)
    forward = np.linspace(1.2, 5.0, 100)
    right = np.column_stack((
        forward,
        -1.0 + 0.08 * np.square(forward - 1.2),
        np.full(forward.shape, 1.20),
    ))
    pixels = project_base_points_to_pixels(
        right,
        intrinsics,
        camera_position,
        camera_pitch_down=math.radians(-10.0),
    )
    cv2.polylines(
        image,
        [np.rint(pixels).astype(np.int32)],
        False,
        255,
        5,
    )

    left_points, right_points = (
        infer_metric_boundary_pair_from_single_track(
            image,
            intrinsics,
            camera_position,
            1.20,
            expected_lane_width=2.0,
            camera_pitch_down=math.radians(-10.0),
            maximum_forward_distance=8.0,
        )
    )

    assert left_points.shape[0] >= 3
    assert left_points.shape == right_points.shape
    assert np.allclose(
        left_points[:, 1] - right_points[:, 1], 2.0, atol=1e-6
    )
    assert np.median(right_points[:3, 1]) < -0.5


def test_centered_single_ribbon_is_not_assigned_to_a_side():
    image = np.zeros((480, 640), dtype=np.uint8)
    cv2.line(image, (320, 180), (320, 360), 255, 6)

    left_points, right_points = (
        infer_metric_boundary_pair_from_single_track(
            image,
            (320.0, 320.0, 320.0, 240.0),
            (0.0, 0.0, 0.80),
            1.20,
            expected_lane_width=2.0,
        )
    )

    assert left_points.shape == (0, 3)
    assert right_points.shape == (0, 3)


def test_fixed_lane_width_recovers_depth_for_ribbons_rising_up_ramp():
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    fx = fy = 500.0
    cx, cy = 320.0, 240.0
    camera_height = 0.80
    forward_samples = np.linspace(2.0, 5.0, 100)
    for lateral in (1.0, -1.0):
        pixels = []
        for forward in forward_samples:
            ribbon_height = 1.20 + 0.25 * (forward - 1.0)
            pixels.append((
                int(round(cx - fx * lateral / forward)),
                int(round(
                    cy - fy * (ribbon_height - camera_height) / forward
                )),
            ))
        cv2.polylines(
            image,
            [np.asarray(pixels, dtype=np.int32)],
            False,
            (0, 0, 255),
            7,
        )

    mask = red_mask_bgr(image, RedBoundaryConfig())
    left_points, right_points = extract_metric_boundary_points(
        mask,
        (fx, fy, cx, cy),
        (0.0, 0.0, camera_height),
        1.20,
        maximum_forward_distance=8.0,
        longitudinal_bin_size=0.05,
        expected_lane_width=2.0,
    )

    assert left_points.shape[0] >= 3
    assert left_points.shape == right_points.shape
    assert np.allclose(
        left_points[:, 1] - right_points[:, 1], 2.0, atol=0.03
    )
    assert np.max(left_points[:, 0]) > 2.5
    corridor = build_ground_corridor(
        left_points,
        right_points,
        image_confidence=1.0,
        maximum_near_extrapolation=2.5,
        polynomial_order=1,
    )
    assert corridor is not None
    assert compute_metric_follow_command(corridor).safe


def test_sparse_paired_curve_uses_shared_centerline_for_safe_extrapolation():
    left = np.array((
        (0.9822, 0.7068, 0.0),
        (1.0711, 0.7213, 0.0),
        (1.3052, 0.7137, 0.0),
        (1.4893, 0.7448, 0.0),
        (1.6855, 0.7858, 0.0),
        (1.8845, 0.8283, 0.0),
        (2.0562, 0.8638, 0.0),
    ))
    right = np.array((
        (1.3052, -1.2509, 0.0),
        (1.4893, -1.2563, 0.0),
        (1.6855, -1.2137, 0.0),
        (1.8845, -1.1658, 0.0),
        (2.0562, -1.1234, 0.0),
        (2.2782, -1.0797, 0.0),
        (2.4508, -1.0531, 0.0),
    ))

    corridor = build_ground_corridor(
        left,
        right,
        image_confidence=1.0,
        maximum_near_extrapolation=2.0,
        polynomial_order=2,
    )

    assert corridor is not None
    assert corridor.left.x_min < 1.0
    assert corridor.right.x_max > 2.4
    assert math.isclose(
        corridor.left.intercept - corridor.right.intercept,
        1.96,
        abs_tol=0.05,
    )
    command = compute_metric_follow_command(
        corridor,
        nominal_speed=0.30,
        lateral_gain=0.45,
        heading_gain=0.55,
        curvature_gain=0.70,
        boundary_safety_margin=0.18,
    )
    assert command.safe
    assert command.linear_x > 0.0
    assert abs(command.angular_z) < 0.20


def test_sample_ground_centerline_returns_metric_path_and_heading():
    corridor = GroundCorridor(
        left=GroundBoundary(0.2, 1.0, 0.5, 6.0, 0.01),
        right=GroundBoundary(0.2, -1.0, 0.5, 6.0, 0.01),
        lookahead_x=1.5,
        center_offset=0.0,
        heading_error=math.atan(0.2),
        minimum_width=2.0,
        confidence=0.9,
    )

    path = sample_ground_centerline(corridor, 0.1, 4.0, count=9)

    assert path.shape == (9, 3)
    assert np.isclose(path[0, 0], 0.5)
    assert np.isclose(path[-1, 0], 4.0)
    assert np.allclose(path[:, 1], 0.2 * path[:, 0])
    assert np.allclose(path[:, 2], math.atan(0.2))


def test_sample_ground_centerline_is_empty_without_forward_span():
    corridor = straight_ground_corridor()

    path = sample_ground_centerline(corridor, 6.1, 6.2)

    assert path.shape == (0, 3)
