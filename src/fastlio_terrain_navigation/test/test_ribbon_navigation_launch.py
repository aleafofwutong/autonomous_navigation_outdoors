from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_combined_launch_is_fail_closed_and_routes_nav2_through_guard():
    source = (
        PACKAGE_ROOT / 'launch' / 'ribbon_terrain_navigation.launch.py'
    ).read_text(encoding='utf-8')

    assert "default_value='/navigation/dry_run/cmd_vel'" in source
    assert "'guard_output_cmd_vel_topic'" in source
    assert "DeclareLaunchArgument('exploration', default_value='false')" in source
    assert "'exploration': LaunchConfiguration('exploration')" in source
    assert "DeclareLaunchArgument('motion_enabled', default_value='false')" in source
    assert "'output_cmd_vel_topic': nav_command_topic" in source
    assert "'costmap_topic': fused_costmap_topic" in source
    assert "'command_mode': 'nav2_guard'" in source
    assert "'required_lidar_sensors': ['front']" in source
    assert "'obstacle_standoff_distance', default_value='2.0'" in source
    assert "'lidar_obstacle_min_z', default_value='0.12'" in source
    assert "'ribbon_pose_time_error_s', default_value='0.10'" in source
    assert "'nav2_vision_steering_weight', default_value='0.70'" in source
    assert (
        "'allow_visual_continuation_on_nav_timeout'," in source
        and "default_value='false'" in source
    )
    assert "'straight_cruise_speed', default_value='0.0'" in source
    assert "'terrain_timeout_s', default_value='1.0'" in source
    assert "'allow_camera_lidar_unknown_progress'" in source
    assert "'unknown_progress_speed', default_value='0.10'" in source
    assert "'metric_history_duration_s', default_value='20.0'" in source
    assert "'lidar_timeout_s', default_value='0.50'" in source
    assert "'semantic_straight_line_only', default_value='true'" in source
    assert "'nav2_max_linear_speed', default_value='0.16'" in source
    assert "'prediction_horizon', default_value='0.80'" in source
    assert "'boundary_safety_margin', default_value='0.18'" in source
    assert "'perception_valid_topic': '/red_boundary/boundary_valid'" in source
    assert "DeclareLaunchArgument('explorer_enabled'" in source
    assert "'explorer_enabled': LaunchConfiguration('explorer_enabled')" in source
    assert "'mapper_params': LaunchConfiguration('mapper_params')" in source
    assert "'explorer_params': LaunchConfiguration('explorer_params')" in source


def test_gazebo_course_combines_camera_lidar_mapping_and_guarded_exploration():
    source = (
        PACKAGE_ROOT / 'launch' / 'gazebo_ribbon_exploration.launch.py'
    ).read_text(encoding='utf-8')

    assert "worlds/red_boundary_course.world" in source
    assert "'terrain_profile': 'red_boundary_course'" in source
    assert "'image_topic': '/red_boundary_camera/image_raw'" in source
    assert "'front_lidar_topic': '/gazebo/points'" in source
    assert "'exploration': 'true'" in source
    assert "'motion_enabled': 'true'" in source
    assert "'ribbon_clear_on_invalid': 'false'" in source
    assert "'ribbon_pose_time_error_s': '0.50'" in source
    assert "'lidar_obstacle_min_z': '0.25'" in source
    assert "'nav2_vision_steering_weight': '0.85'" in source
    assert "'terrain_timeout_s': '2.0'" in source
    assert "'allow_camera_lidar_unknown_progress': 'true'" in source
    assert "'max_forward_speed': '1.0'" in source
    assert "'nav2_max_linear_speed': '1.0'" in source
    assert "'nav2_min_linear_speed': '0.0'" in source
    assert "'nav2_linear_velocity_std': '0.50'" in source
    assert "'allow_visual_continuation_on_nav_timeout': 'true'" in source
    assert "'visual_continuation_speed': '0.30'" in source
    assert "'straight_cruise_speed': '1.0'" in source
    assert "'straight_cruise_min_input_speed': '0.60'" in source
    assert "'straight_cruise_max_angular_speed': '0.06'" in source
    assert "'straight_cruise_max_curvature': '0.05'" in source
    assert "'straight_cruise_max_heading_error': '0.08'" in source
    assert "'straight_cruise_max_center_offset': '0.10'" in source
    assert "'unknown_progress_speed': '1.0'" in source
    assert "'prediction_horizon': '1.25'" in source
    assert "'boundary_safety_margin': '0.10'" in source
    assert "'terrain_stop_distance': '0.80'" in source
    assert "'allow_terrain_rotation_recovery': 'true'" in source
    assert "'terrain_rotation_recovery_horizon': '0.35'" in source
    assert "'max_linear_speed': 1.0" in source
    assert "'max_linear_mps': 1.0" in source
    assert "'metric_history_duration_s': '120.0'" in source
    assert "'lidar_timeout_s': '1.5'" in source
    assert "'lidar_outlier_min_neighbors': '5'" in source
    assert "'semantic_straight_line_only': 'false'" in source
    assert "'/navigation/sim/dry_run/cmd_vel'" in source


def test_single_camera_fuser_optional_topic_lists_have_empty_defaults():
    source = (
        PACKAGE_ROOT / 'fastlio_terrain_navigation'
        / 'ribbon_costmap_fuser.py'
    ).read_text(encoding='utf-8')

    assert "declare_parameter('additional_boundary_cloud_topics', [])" in source
    assert "declare_parameter('additional_perception_valid_topics', [])" in source
    assert "declare_parameter('source_mask_topics', [])" in source


def test_nav2_costmap_source_is_remappable_for_ribbon_overlay():
    source = (PACKAGE_ROOT / 'launch' / 'nav2_stack.launch.py').read_text(
        encoding='utf-8'
    )

    assert "'costmap_topic', default_value='/terrain_map/costmap'" in source
    assert source.count("('/terrain_map/costmap', costmap_topic)") == 2
