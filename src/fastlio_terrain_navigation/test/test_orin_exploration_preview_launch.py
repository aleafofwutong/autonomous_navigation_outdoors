from pathlib import Path


SOURCE = (
    Path(__file__).parents[1]
    / 'launch'
    / 'orin_exploration_preview.launch.py'
).read_text()


def test_preview_uses_real_front_sensor_and_robot_frames():
    assert "default_value='/front_lidar'" in SOURCE
    assert "default_value='/odom/current_pose'" in SOURCE
    assert "default_value='odom'" in SOURCE
    assert "default_value='base_link'" in SOURCE
    assert "'use_rear': False" in SOURCE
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
        "executable='bag_lidar_bridge'",
        "executable='terrain_mapper'",
        "executable='terrain_path_projector'",
        "executable='terrain_explorer'",
        "executable='navigation_command_gate'",
    ):
        assert executable in SOURCE
    assert "package_share + '/launch/nav2_stack.launch.py'" in SOURCE


def test_preview_excludes_indoor_ceiling_from_25d_overhang_layer():
    assert "'max_relative_z': 1.20" in SOURCE
    assert "'terrain_interpolation_radius': 0.80" in SOURCE
