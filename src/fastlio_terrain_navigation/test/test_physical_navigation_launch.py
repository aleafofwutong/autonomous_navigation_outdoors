from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_physical_launch_defaults_to_dry_run_without_exploration():
    source = (
        PACKAGE_ROOT / 'launch' / 'physical_terrain_navigation.launch.py'
    ).read_text(encoding='utf-8')

    assert "default_value='/navigation/dry_run/cmd_vel'" in source
    assert "'start_nav2': 'true'" in source
    assert "'exploration': 'false'" in source
    assert "'publish_robot_state': 'false'" in source
    assert "'publish_grid_map': LaunchConfiguration('publish_grid_map')" in source


def test_all_nav2_motion_sources_use_configurable_output_topic():
    source = (
        PACKAGE_ROOT / 'launch' / 'nav2_stack.launch.py'
    ).read_text(encoding='utf-8')

    assert "DeclareLaunchArgument(\n            'output_cmd_vel_topic'" in source
    assert "('cmd_vel_smoothed', output_cmd_vel_topic)" in source
    assert "remappings=[('cmd_vel', output_cmd_vel_topic)]" in source
