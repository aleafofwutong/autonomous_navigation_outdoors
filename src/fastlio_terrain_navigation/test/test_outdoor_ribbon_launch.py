from pathlib import Path


LAUNCH_DIR = Path(__file__).parents[1] / 'launch'
SOURCE = (LAUNCH_DIR / 'outdoor_ribbon_navigation.launch.py').read_text()
STEREO = (LAUNCH_DIR / 'orin_ribbon_stereo_navigation.launch.py').read_text()
DEPTH = (LAUNCH_DIR / 'orin_ribbon_depth_navigation.launch.py').read_text()
FOLLOWER = (
    Path(__file__).parents[1]
    / 'fastlio_terrain_navigation'
    / 'red_boundary_follower.py'
).read_text()


def test_outdoor_launch_defaults_to_dry_run_and_unverified_extrinsics():
    assert "DeclareLaunchArgument('motion_enabled', default_value='false')" in SOURCE
    assert "DeclareLaunchArgument('extrinsics_verified', default_value='false')" in SOURCE
    assert "default_value='/navigation/dry_run/cmd_vel'" in SOURCE
    assert "'use_lidar_guard': True" in SOURCE
    assert "'obstacle_standoff_distance': 2.0" in SOURCE


def test_outdoor_launch_uses_external_range_without_monocular_fallback():
    assert "executable='ribbon_metric_ranger'" in SOURCE
    assert "'metric_range_mode': 'external'" in SOURCE
    assert "'publish_metric_boundaries': False" in SOURCE
    assert "'/red_boundary/ranged_boundary_cloud'" in SOURCE
    assert "'clear_on_invalid': True" in SOURCE
    assert "external_range_unavailable" in FOLLOWER


def test_explicit_stereo_and_depth_entry_points_exist():
    assert "'ranging_mode': 'stereo'" in STEREO
    assert 'ribbon_metric_ranger_stereo.yaml' in STEREO
    assert "'ranging_mode': 'depth'" in DEPTH
    assert 'ribbon_metric_ranger_depth.yaml' in DEPTH
