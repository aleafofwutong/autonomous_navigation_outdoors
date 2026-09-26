"""Outdoor Nav2 ribbon navigation with calibrated stereo or depth ranging."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')
    follower_params = package_share + '/config/red_boundary_follower.yaml'
    default_ranger_params = (
        package_share + '/config/ribbon_metric_ranger_depth.yaml'
    )
    terrain_launch = package_share + '/launch/terrain_navigation.launch.py'
    use_sim_time = LaunchConfiguration('use_sim_time')
    nav_command_topic = '/ribbon_navigation/nav_cmd_vel'
    fused_costmap_topic = '/terrain_map/ribbon_costmap'

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('exploration', default_value='false'),
        DeclareLaunchArgument('motion_enabled', default_value='false'),
        DeclareLaunchArgument('ranging_mode', default_value='depth'),
        DeclareLaunchArgument(
            'ranger_params_file', default_value=default_ranger_params
        ),
        DeclareLaunchArgument(
            'primary_image_topic', default_value='/front_camera/image'
        ),
        DeclareLaunchArgument(
            'primary_camera_info_topic',
            default_value='/front_camera/camera_info',
        ),
        DeclareLaunchArgument(
            'secondary_image_topic', default_value='/camera/color/image_raw'
        ),
        DeclareLaunchArgument(
            'secondary_camera_info_topic',
            default_value='/camera/color/camera_info',
        ),
        DeclareLaunchArgument(
            'depth_image_topic', default_value='/camera/depth/image_raw'
        ),
        DeclareLaunchArgument(
            'depth_camera_info_topic',
            default_value='/camera/depth/camera_info',
        ),
        DeclareLaunchArgument(
            'input_cloud_topic', default_value='/cloud_registered'
        ),
        DeclareLaunchArgument(
            'input_odometry_topic', default_value='/Odometry'
        ),
        DeclareLaunchArgument('base_frame', default_value='base_footprint'),
        DeclareLaunchArgument('extrinsics_verified', default_value='false'),
        DeclareLaunchArgument('use_tf_extrinsics', default_value='true'),
        DeclareLaunchArgument(
            'guard_output_cmd_vel_topic',
            default_value='/navigation/dry_run/cmd_vel',
        ),
        DeclareLaunchArgument(
            'front_lidar_topic', default_value='/front_lidar'
        ),
        DeclareLaunchArgument(
            'require_estop_heartbeat', default_value='true'
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(terrain_launch),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'start_nav2': 'true',
                'rviz': LaunchConfiguration('rviz'),
                'exploration': LaunchConfiguration('exploration'),
                'input_cloud_topic': LaunchConfiguration(
                    'input_cloud_topic'
                ),
                'input_odometry_topic': LaunchConfiguration(
                    'input_odometry_topic'
                ),
                'output_cmd_vel_topic': nav_command_topic,
                'costmap_topic': fused_costmap_topic,
            }.items(),
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='ribbon_metric_ranger',
            name='ribbon_metric_ranger',
            output='screen',
            parameters=[
                LaunchConfiguration('ranger_params_file'),
                {
                    'use_sim_time': use_sim_time,
                    'mode': LaunchConfiguration('ranging_mode'),
                    'primary_image_topic': LaunchConfiguration(
                        'primary_image_topic'
                    ),
                    'primary_camera_info_topic': LaunchConfiguration(
                        'primary_camera_info_topic'
                    ),
                    'secondary_image_topic': LaunchConfiguration(
                        'secondary_image_topic'
                    ),
                    'secondary_camera_info_topic': LaunchConfiguration(
                        'secondary_camera_info_topic'
                    ),
                    'depth_image_topic': LaunchConfiguration(
                        'depth_image_topic'
                    ),
                    'depth_camera_info_topic': LaunchConfiguration(
                        'depth_camera_info_topic'
                    ),
                    'base_frame': LaunchConfiguration('base_frame'),
                    'extrinsics_verified': ParameterValue(
                        LaunchConfiguration('extrinsics_verified'),
                        value_type=bool,
                    ),
                    'use_tf_extrinsics': ParameterValue(
                        LaunchConfiguration('use_tf_extrinsics'),
                        value_type=bool,
                    ),
                },
            ],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='ribbon_costmap_fuser',
            name='ribbon_costmap_fuser',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'boundary_cloud_topic': (
                    '/red_boundary/ranged_boundary_cloud'
                ),
                'perception_valid_topic': '/red_boundary/range_valid',
                'base_frame': LaunchConfiguration('base_frame'),
                'output_costmap_topic': fused_costmap_topic,
                'output_mask_topic': '/terrain_map/ribbon_mask',
                'observation_ttl_s': 2.0,
                'clear_on_invalid': True,
                'boundary_thickness_m': 0.12,
            }],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='red_boundary_follower',
            name='red_boundary_follower',
            output='screen',
            parameters=[
                follower_params,
                {
                    'use_sim_time': use_sim_time,
                    'metric_range_mode': 'external',
                    'external_range_cloud_topic': (
                        '/red_boundary/ranged_boundary_cloud'
                    ),
                    'external_range_valid_topic': (
                        '/red_boundary/range_valid'
                    ),
                    'publish_metric_boundaries': False,
                    'command_mode': 'nav2_guard',
                    'input_cmd_vel_topic': nav_command_topic,
                    'output_cmd_vel_topic': LaunchConfiguration(
                        'guard_output_cmd_vel_topic'
                    ),
                    'motion_enabled': ParameterValue(
                        LaunchConfiguration('motion_enabled'), value_type=bool
                    ),
                    'image_topic': LaunchConfiguration(
                        'primary_image_topic'
                    ),
                    'camera_info_topic': LaunchConfiguration(
                        'primary_camera_info_topic'
                    ),
                    'base_frame': LaunchConfiguration('base_frame'),
                    'camera_pose_verified': ParameterValue(
                        LaunchConfiguration('extrinsics_verified'),
                        value_type=bool,
                    ),
                    'require_camera_info': True,
                    'front_lidar_topic': LaunchConfiguration(
                        'front_lidar_topic'
                    ),
                    'required_lidar_sensors': ['front'],
                    'use_lidar_guard': True,
                    'max_forward_speed': 0.10,
                    'obstacle_standoff_distance': 2.0,
                    'nominal_speed': 0.10,
                    'minimum_tracking_speed': 0.10,
                    'require_estop_heartbeat': ParameterValue(
                        LaunchConfiguration('require_estop_heartbeat'),
                        value_type=bool,
                    ),
                },
            ],
        ),
    ])

