"""Isolated Gazebo exploration plus the same monitor UI on localhost:8082."""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    terrain = get_package_share_directory('fastlio_terrain_navigation')
    web = get_package_share_directory('m1_terrain_teleop_web')
    fastdds_profile = os.path.join(
        web, 'config/fastdds_udp_only.xml')
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '92'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp'),
        SetEnvironmentVariable(
            'FASTRTPS_DEFAULT_PROFILES_FILE', fastdds_profile),
        SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument(
            'python_executable', default_value=sys.executable),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                terrain, 'launch/gazebo_terrain_demo.launch.py')),
            launch_arguments={
                'gui': LaunchConfiguration('gui'),
                'rviz': LaunchConfiguration('rviz'),
                'exploration': 'true',
                'explorer_enabled': 'false',
                'web_control': 'true',
                'output_cmd_vel_topic': '/navigation/sim/dry_run/cmd_vel',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                web, 'launch/teleop_web.launch.py')),
            launch_arguments={
                'python_executable': LaunchConfiguration('python_executable'),
                'config': os.path.join(web, 'config/teleop_sim.yaml'),
            }.items(),
        ),
    ])
