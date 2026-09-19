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
    assert "'obstacle_standoff_distance': 2.0" in source


def test_nav2_costmap_source_is_remappable_for_ribbon_overlay():
    source = (PACKAGE_ROOT / 'launch' / 'nav2_stack.launch.py').read_text(
        encoding='utf-8'
    )

    assert "'costmap_topic', default_value='/terrain_map/costmap'" in source
    assert source.count("('/terrain_map/costmap', costmap_topic)") == 2
