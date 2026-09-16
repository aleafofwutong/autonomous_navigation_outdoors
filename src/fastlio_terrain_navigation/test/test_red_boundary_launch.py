from pathlib import Path


def test_red_boundary_launch_defaults_are_fail_closed():
    source = (
        Path(__file__).resolve().parents[1]
        / 'launch'
        / 'red_boundary_navigation.launch.py'
    ).read_text(encoding='utf-8')

    assert "default_value='/navigation/dry_run/cmd_vel'" in source
    assert (
        "DeclareLaunchArgument('motion_enabled', default_value='false')"
        in source
    )
    assert (
        "DeclareLaunchArgument('use_terrain_guard', default_value='true')"
        in source
    )
    assert (
        "DeclareLaunchArgument('require_camera_info', default_value='true')"
        in source
    )
    assert (
        "DeclareLaunchArgument('camera_pose_verified', default_value='false')"
        in source
    )
    assert (
        "DeclareLaunchArgument('start_terrain_mapping', default_value='true')"
        in source
    )
    assert 'terrain_mapping_only.launch.py' in source
