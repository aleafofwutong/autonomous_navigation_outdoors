from pathlib import Path


def test_web_simulation_launch_uses_isolated_fail_closed_velocity_chain():
    package = Path(__file__).parents[1]
    launch = (package / 'launch/gazebo_web_exploration.launch.py').read_text()
    terrain = (package.parents[2] / 'src/fastlio_terrain_navigation'
               / 'launch/gazebo_ribbon_exploration.launch.py').read_text()
    config = (package / 'config/teleop_sim.yaml').read_text()
    assert "'explorer_enabled': 'false'" in launch
    assert "'web_control': 'true'" in launch
    assert 'gazebo_ribbon_exploration.launch.py' in launch
    assert "'/navigation/sim/dry_run/cmd_vel'" in terrain
    assert "condition=IfCondition(LaunchConfiguration('web_control'))" in terrain
    assert "'terrain_profile': 'red_boundary_course'" in terrain
    assert "'image_topic': '/red_boundary_camera/image_raw'" in terrain
    assert "'front_lidar_topic': '/gazebo/points'" in terrain
    assert 'runtime.target: simulation' in config
    assert "SetEnvironmentVariable('ROS_DOMAIN_ID', '92')" in launch
    assert "SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1')" in launch
    assert "'FASTRTPS_DEFAULT_PROFILES_FILE', fastdds_profile" in launch
    assert "SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4')" in launch
    assert (package / 'config/fastdds_udp_only.xml').exists()
    assert 'web.host: "127.0.0.1"' in config
    assert 'web.port: 8082' in config
