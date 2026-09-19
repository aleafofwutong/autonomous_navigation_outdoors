"""Start classical red-ribbon road following with fail-closed output."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')
    default_params = package_share + '/config/red_boundary_follower.yaml'

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('start_terrain_mapping', default_value='true'),
        DeclareLaunchArgument(
            'input_cloud_topic', default_value='/cloud_registered'
        ),
        DeclareLaunchArgument(
            'input_odometry_topic', default_value='/Odometry'
        ),
        DeclareLaunchArgument(
            'image_topic', default_value='/sentry_env_sense/camera_0/image'
        ),
        DeclareLaunchArgument(
            'camera_info_topic',
            default_value='/sentry_env_sense/camera_0/camera_info',
        ),
        DeclareLaunchArgument(
            'output_cmd_vel_topic',
            default_value='/navigation/dry_run/cmd_vel',
        ),
        DeclareLaunchArgument('motion_enabled', default_value='false'),
        DeclareLaunchArgument('use_terrain_guard', default_value='true'),
        DeclareLaunchArgument('use_lidar_guard', default_value='true'),
        DeclareLaunchArgument(
            'front_lidar_topic', default_value='/front_lidar'
        ),
        DeclareLaunchArgument('rear_lidar_topic', default_value='/rear_lidar'),
        DeclareLaunchArgument(
            'emergency_stop_topic',
            default_value='/red_boundary/emergency_stop',
        ),
        DeclareLaunchArgument(
            'require_estop_heartbeat', default_value='true'
        ),
        DeclareLaunchArgument('nominal_speed', default_value='0.10'),
        DeclareLaunchArgument(
            'minimum_tracking_speed', default_value='0.10'
        ),
        DeclareLaunchArgument('require_camera_info', default_value='true'),
        DeclareLaunchArgument('camera_pose_verified', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                package_share + '/launch/terrain_mapping_only.launch.py'
            ),
            condition=IfCondition(
                LaunchConfiguration('start_terrain_mapping')
            ),
            launch_arguments={
                'use_sim_time': 'false',
                'publish_grid_map': 'false',
                'input_cloud_topic': LaunchConfiguration(
                    'input_cloud_topic'
                ),
                'input_odometry_topic': LaunchConfiguration(
                    'input_odometry_topic'
                ),
            }.items(),
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='red_boundary_follower',
            name='red_boundary_follower',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'image_topic': LaunchConfiguration('image_topic'),
                    'camera_info_topic': LaunchConfiguration(
                        'camera_info_topic'
                    ),
                    'output_cmd_vel_topic': LaunchConfiguration(
                        'output_cmd_vel_topic'
                    ),
                    'motion_enabled': ParameterValue(
                        LaunchConfiguration('motion_enabled'), value_type=bool
                    ),
                    'nominal_speed': ParameterValue(
                        LaunchConfiguration('nominal_speed'), value_type=float
                    ),
                    'minimum_tracking_speed': ParameterValue(
                        LaunchConfiguration('minimum_tracking_speed'),
                        value_type=float,
                    ),
                    'max_forward_speed': 0.10,
                    'obstacle_standoff_distance': 2.0,
                    'front_lidar_topic': LaunchConfiguration(
                        'front_lidar_topic'
                    ),
                    'rear_lidar_topic': LaunchConfiguration(
                        'rear_lidar_topic'
                    ),
                    'emergency_stop_topic': LaunchConfiguration(
                        'emergency_stop_topic'
                    ),
                    'require_estop_heartbeat': ParameterValue(
                        LaunchConfiguration('require_estop_heartbeat'),
                        value_type=bool,
                    ),
                    'use_lidar_guard': ParameterValue(
                        LaunchConfiguration('use_lidar_guard'),
                        value_type=bool,
                    ),
                    'use_terrain_guard': ParameterValue(
                        LaunchConfiguration('use_terrain_guard'),
                        value_type=bool,
                    ),
                    'require_camera_info': ParameterValue(
                        LaunchConfiguration('require_camera_info'),
                        value_type=bool,
                    ),
                    'camera_pose_verified': ParameterValue(
                        LaunchConfiguration('camera_pose_verified'),
                        value_type=bool,
                    ),
                },
            ],
        ),
    ])
