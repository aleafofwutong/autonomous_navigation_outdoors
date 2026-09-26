from pathlib import Path


SOURCE = (
    Path(__file__).parents[1]
    / 'launch'
    / 'orin_exploration_preview.launch.py'
).read_text()
RELAY_SOURCE = (
    Path(__file__).parents[1]
    / 'fastlio_terrain_navigation'
    / 'compressed_image_relay.py'
).read_text()
FUSER_SOURCE = (
    Path(__file__).parents[1]
    / 'fastlio_terrain_navigation'
    / 'ribbon_costmap_fuser.py'
).read_text()


def test_preview_uses_real_front_sensor_and_robot_frames():
    assert "default_value='/front_lidar'" in SOURCE
    assert "default_value='/odom/current_pose'" in SOURCE
    assert "default_value='odom'" in SOURCE
    assert "default_value='base_link'" in SOURCE
    assert "package='fastlio_terrain_navigation_cpp'" in SOURCE
    assert "name='front_lidar_static_tf'" in SOURCE
    assert "'--child-frame-id', 'rslidar_head'" in SOURCE


def test_preview_routes_motion_only_through_disabled_command_gate():
    assert "dry_run_cmd_topic = '/navigation/dry_run/cmd_vel'" in SOURCE
    assert "'output_cmd_vel_topic': dry_run_cmd_topic" in SOURCE
    assert "'output_topic': '/terrain_strategy/cmd_move_norm'" in SOURCE
    assert "executable='navigation_command_gate'" in SOURCE
    assert SOURCE.count("'enabled': False") >= 2
    assert "default_value='/cmd_vel'" not in SOURCE


def test_preview_runs_terrain_mapping_nav2_and_frontier_exploration():
    for executable in (
        "executable='semantic_cloud_register'",
        "executable='ribbon_lidar_fusion'",
        "executable='local_terrain_map'",
        "executable='terrain_mapper'",
        "executable='terrain_path_projector'",
        "executable='red_boundary_follower'",
        "executable='ribbon_costmap_fuser'",
        "executable='terrain_explorer'",
        "executable='navigation_command_gate'",
    ):
        assert executable in SOURCE
    assert "package_share + '/launch/nav2_stack.launch.py'" in SOURCE
    assert "fused_costmap_topic = '/terrain_map/ribbon_costmap'" in SOURCE
    assert SOURCE.count("'costmap_topic': fused_costmap_topic") == 2
    assert "'spin_action_name': spin_action" in SOURCE


def test_preview_maps_camera_tape_without_enabling_visual_motion():
    assert "executable='compressed_image_relay'" in SOURCE
    assert "'/remote/front_camera/image_compressed'" in SOURCE
    assert "'motion_enabled': False" in SOURCE
    assert "'use_lidar_guard': False" in SOURCE
    assert "'camera_pose_verified': False" in SOURCE
    assert "'semantic_ribbon_width': 0.04" in SOURCE
    assert "'semantic_straight_line_only': True" in SOURCE
    assert "'perception_valid_topic': '/red_boundary/boundary_valid'" in SOURCE
    assert "'output_mask_topic': '/terrain_map/ribbon_mask'" in SOURCE
    assert "'maximum_pose_time_error_s': 0.10" in SOURCE
    assert "'observation_ttl_s': 0.0" in SOURCE
    assert "'publish_grid_map': True" in SOURCE
    assert "'ribbon_mask_topic': '/terrain_map/ribbon_mask'" in SOURCE
    assert "'/red_boundary/lidar_fused_cloud'" in SOURCE
    assert "'/red_boundary/lidar_fusion_valid'" in SOURCE


def test_preview_requires_verified_lidar_camera_extrinsics():
    assert "'ribbon_lidar_extrinsics_verified'" in SOURCE
    assert "default_value='false'" in SOURCE
    assert "'extrinsics_verified': ParameterValue(" in SOURCE


def test_preview_fuses_front_and_rear_camera_boundaries():
    assert "name='rear_camera_decompressor'" in SOURCE
    assert "name='rear_red_boundary_follower'" in SOURCE
    assert "'camera_x': -0.30" in SOURCE
    assert "'camera_yaw_deg': 180.0" in SOURCE
    assert "'/red_boundary/rear/boundary_cloud'" in SOURCE
    assert "'/red_boundary/rear/boundary_valid'" in SOURCE
    assert "'additional_boundary_cloud_topics'" in SOURCE
    assert "'additional_perception_valid_topics'" in SOURCE
    assert 'self.last_observation_time[source_index]' in FUSER_SOURCE


def test_camera_relay_accepts_sensor_qos_and_preserves_capture_time():
    assert RELAY_SOURCE.count('qos_profile_sensor_data') >= 3
    assert 'output.header = message.header' in RELAY_SOURCE


def test_preview_excludes_indoor_ceiling_from_25d_overhang_layer():
    assert "'max_relative_z': 1.20" in SOURCE
    assert "'terrain_interpolation_radius': 0.80" in SOURCE
