"""Run the self-contained moving X30 terrain-navigation demonstration."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('start_nav2', default_value='true'),
        DeclareLaunchArgument('exploration', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                package_share + '/launch/terrain_navigation.launch.py'
            ),
            launch_arguments={
                'simulation': 'true',
                'use_sim_time': 'false',
                'rviz': LaunchConfiguration('rviz'),
                'start_nav2': LaunchConfiguration('start_nav2'),
                'exploration': LaunchConfiguration('exploration'),
            }.items(),
        ),
    ])
