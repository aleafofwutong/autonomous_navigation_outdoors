from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_orin_ribbon_preview_is_isolated_and_fail_closed():
    source = (
        PACKAGE_ROOT / 'launch' / 'orin_ribbon_preview.launch.py'
    ).read_text(encoding='utf-8')

    assert "'image_topic': '/front_camera/image'" in source
    assert "'/navigation/ribbon_preview/cmd_vel'" in source
    assert "'motion_enabled': False" in source
    assert "'camera_pose_verified': False" in source
    assert "'require_camera_info': False" in source
    assert "'required_lidar_sensors': ['front']" in source
    assert "'obstacle_standoff_distance': 2.0" in source
    assert "'output_costmap_topic': '/terrain_map/ribbon_costmap'" in source
    assert "'perception_valid_topic': '/red_boundary/boundary_valid'" in source
    assert "'semantic_ribbon_width': 0.04" in source
    assert "'observation_ttl_s': 0.0" in source


def test_ribbon_preview_service_starts_only_preview_launch():
    service = (
        PACKAGE_ROOT.parents[1]
        / 'deploy' / 'orin' / 'm1-ribbon-preview.service'
    ).read_text(encoding='utf-8')
    script = (
        PACKAGE_ROOT.parents[1]
        / 'deploy' / 'orin' / 'start_m1_ribbon_preview.sh'
    ).read_text(encoding='utf-8')

    assert 'After=m1-autonomy-stack.service' in service
    assert 'start_m1_ribbon_preview.sh' in service
    assert 'orin_ribbon_preview.launch.py' in script
    assert 'terrain_strategy' not in script
    assert script.index('source /opt/ros/humble/setup.bash') < script.index(
        'set -u'
    )
