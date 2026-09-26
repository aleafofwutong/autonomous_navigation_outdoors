"""Launch the safe forward-probe and dual-lidar fusion state machine."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enabled', default_value='false'),
        DeclareLaunchArgument('front_topic', default_value='/front_lidar'),
        DeclareLaunchArgument('rear_topic', default_value='/rear_lidar'),
        DeclareLaunchArgument(
            'odometry_topic', default_value='/odom/current_pose'),
        DeclareLaunchArgument(
            'output_cmd_vel_topic',
            default_value='/navigation/probe_mapping/dry_run/cmd_vel'),
        DeclareLaunchArgument(
            'fused_cloud_topic',
            default_value='/navigation/probe_mapping/fused_cloud'),
        Node(
            package='fastlio_terrain_navigation',
            executable='probe_mapping_state_machine',
            name='probe_mapping_state_machine',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'enabled': LaunchConfiguration('enabled'),
                'front_topic': LaunchConfiguration('front_topic'),
                'rear_topic': LaunchConfiguration('rear_topic'),
                'odometry_topic': LaunchConfiguration('odometry_topic'),
                'output_cmd_vel_topic': LaunchConfiguration(
                    'output_cmd_vel_topic'),
                'fused_cloud_topic': LaunchConfiguration(
                    'fused_cloud_topic'),
            }],
        ),
    ])
