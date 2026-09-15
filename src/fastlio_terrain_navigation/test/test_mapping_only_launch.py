from pathlib import Path


def test_mapping_only_launch_has_no_motion_or_navigation_nodes():
    source = (
        Path(__file__).parents[1]
        / 'launch'
        / 'terrain_mapping_only.launch.py'
    ).read_text(encoding='utf-8')

    assert "executable='fastlio_pose_bridge'" in source
    assert "executable='terrain_mapper'" in source
    for forbidden in (
        'cmd_vel',
        'gazebo_motion_bridge',
        'nav2_stack',
        'terrain_explorer',
        'velocity_smoother',
    ):
        assert forbidden not in source
