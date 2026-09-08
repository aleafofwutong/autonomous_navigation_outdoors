"""Replay a dual-lidar bag through terrain mapping and Nav2."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')
    terrain_launch = package_share + '/launch/terrain_navigation.launch.py'
    bag_path = LaunchConfiguration('bag_path')
    playback_rate = LaunchConfiguration('playback_rate')

    return LaunchDescription([
        DeclareLaunchArgument('bag_path'),
        DeclareLaunchArgument('playback_rate', default_value='0.5'),
        DeclareLaunchArgument('start_nav2', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('exploration', default_value='false'),
        DeclareLaunchArgument('play', default_value='true'),
        DeclareLaunchArgument(
            'front_translation', default_value='[0.28, 0.0, 0.0]'
        ),
        DeclareLaunchArgument(
            'front_rotation_xyzw', default_value='[0.0, 0.0, 1.0, 0.0]'
        ),
        DeclareLaunchArgument(
            'rear_translation', default_value='[-0.28, 0.0, 0.0]'
        ),
        DeclareLaunchArgument(
            'rear_rotation_xyzw', default_value='[0.0, 0.0, 0.0, 1.0]'
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(terrain_launch),
            launch_arguments={
                'use_sim_time': 'true',
                'simulation': 'false',
                'start_nav2': LaunchConfiguration('start_nav2'),
                'rviz': LaunchConfiguration('rviz'),
                'exploration': LaunchConfiguration('exploration'),
            }.items(),
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='bag_lidar_bridge',
            name='bag_lidar_bridge',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'front_translation': LaunchConfiguration(
                    'front_translation'
                ),
                'front_rotation_xyzw': LaunchConfiguration(
                    'front_rotation_xyzw'
                ),
                'rear_translation': LaunchConfiguration('rear_translation'),
                'rear_rotation_xyzw': LaunchConfiguration(
                    'rear_rotation_xyzw'
                ),
            }],
        ),
        ExecuteProcess(
            condition=IfCondition(LaunchConfiguration('play')),
            cmd=[
                'ros2', 'bag', 'play', bag_path,
                '--storage', 'sqlite3',
                '--clock', '50',
                '--rate', playback_rate,
                '--delay', '5.0',
                '--disable-keyboard-controls',
                '--topics',
                '/front_lidar',
                '/rear_lidar',
                '/odom/current_pose',
            ],
            output='screen',
        ),
    ])

