"""Run the complete terrain navigation stack with motion safely isolated."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')

    return LaunchDescription([
        DeclareLaunchArgument(
            'input_cloud_topic', default_value='/cloud_registered'
        ),
        DeclareLaunchArgument(
            'input_odometry_topic', default_value='/Odometry'
        ),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument(
            'output_cmd_vel_topic',
            default_value='/navigation/dry_run/cmd_vel',
            description=(
                'Final Nav2 velocity output. Keep the default for deployment '
                'checks; set the robot command topic explicitly only for a '
                'supervised motion test.'
            ),
        ),
        DeclareLaunchArgument('publish_grid_map', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                package_share + '/launch/terrain_navigation.launch.py'
            ),
            launch_arguments={
                'use_sim_time': 'false',
                'simulation': 'false',
                'start_nav2': 'true',
                'rviz': 'false',
                'exploration': 'false',
                'publish_robot_state': 'false',
                'publish_grid_map': LaunchConfiguration('publish_grid_map'),
                'input_cloud_topic': LaunchConfiguration(
                    'input_cloud_topic'
                ),
                'input_odometry_topic': LaunchConfiguration(
                    'input_odometry_topic'
                ),
                'map_frame': LaunchConfiguration('map_frame'),
                'output_cmd_vel_topic': LaunchConfiguration(
                    'output_cmd_vel_topic'
                ),
            }.items(),
        ),
    ])
