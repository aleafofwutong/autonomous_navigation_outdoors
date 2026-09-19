"""Real M1 terrain exploration with a disabled-by-default command gate."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')
    mapper_params = package_share + '/config/terrain_mapper.yaml'
    explorer_params = package_share + '/config/terrain_explorer.yaml'
    nav2_params = package_share + '/config/nav2_params.yaml'
    map_frame = LaunchConfiguration('map_frame')
    base_frame = LaunchConfiguration('base_frame')
    odometry_topic = LaunchConfiguration('odometry_topic')
    front_lidar_topic = LaunchConfiguration('front_lidar_topic')
    exploration = LaunchConfiguration('exploration')
    registered_cloud_topic = '/navigation/front_cloud_registered'
    dry_run_cmd_topic = '/navigation/dry_run/cmd_vel'

    rewritten_nav2_params = RewrittenYaml(
        source_file=nav2_params,
        param_rewrites={
            'use_sim_time': 'false',
            'global_frame': map_frame,
            'robot_base_frame': base_frame,
            'odom_topic': odometry_topic,
        },
        convert_types=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument('map_frame', default_value='odom'),
        DeclareLaunchArgument('base_frame', default_value='base_link'),
        DeclareLaunchArgument(
            'odometry_topic', default_value='/odom/current_pose'),
        DeclareLaunchArgument(
            'front_lidar_topic', default_value='/front_lidar'),
        DeclareLaunchArgument('exploration', default_value='true'),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='front_lidar_static_tf',
            arguments=[
                '--x', '0.36615', '--y', '0', '--z', '0',
                '--qx', '0', '--qy', '0.707106781187',
                '--qz', '0', '--qw', '0.707106781187',
                '--frame-id', 'base_link',
                '--child-frame-id', 'rslidar_head',
            ],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='bag_lidar_bridge',
            name='orin_front_lidar_registration',
            output='screen',
            parameters=[{
                'use_front': True,
                # Rear lidar currently uses a non-wall-clock timestamp. Keep it
                # out until source-time synchronization is corrected.
                'use_rear': False,
                'front_topic': front_lidar_topic,
                'input_odometry_topic': odometry_topic,
                'output_cloud_topic': registered_cloud_topic,
                'output_odometry_topic': '/navigation/odometry_3d',
                'map_frame': map_frame,
                'front_translation': [0.36615, 0.0, 0.0],
                'front_rotation_xyzw': [
                    0.0, 0.707106781187, 0.0, 0.707106781187,
                ],
                'min_cloud_period_s': 0.10,
            }],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='terrain_mapper',
            name='terrain_mapper',
            output='screen',
            parameters=[
                mapper_params,
                {
                    'input_cloud_topic': registered_cloud_topic,
                    'odometry_topic': odometry_topic,
                    'map_frame': map_frame,
                    'sensor_offset_x': 0.36615,
                    'sensor_offset_y': 0.0,
                    'sensor_offset_z': 0.0,
                    # Indoor ceiling returns overlap the floor in a 2.5D
                    # cell. Exclude high overhead structure while retaining
                    # low beams and obstacles within the robot envelope.
                    'max_relative_z': 1.20,
                    # Close the X30 ground-return blind ring only when it is
                    # enclosed by measured terrain of a consistent height.
                    'terrain_interpolation_radius': 0.80,
                    'pose_sync_tolerance_s': 0.35,
                    'publish_grid_map': False,
                },
            ],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='terrain_path_projector',
            name='terrain_path_projector',
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                package_share + '/launch/nav2_stack.launch.py'),
            launch_arguments={
                'use_sim_time': 'false',
                'params_file': rewritten_nav2_params,
                # Nav2 always writes to this intermediate topic. The separate
                # command gate is the only route to the real strategy input.
                'output_cmd_vel_topic': dry_run_cmd_topic,
                'costmap_topic': '/terrain_map/costmap',
            }.items(),
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='terrain_explorer',
            name='terrain_explorer',
            output='screen',
            condition=IfCondition(exploration),
            parameters=[
                explorer_params,
                {
                    'costmap_topic': '/terrain_map/costmap',
                    'odometry_topic': odometry_topic,
                    'action_name': '/navigate_to_pose',
                    'enabled': False,
                },
            ],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='navigation_command_gate',
            name='navigation_command_gate',
            output='screen',
            parameters=[{
                'input_topic': dry_run_cmd_topic,
                'output_topic': '/terrain_strategy/cmd_move_norm',
                'enabled': False,
                'input_timeout_s': 0.30,
                'linear_reference_mps': 0.65,
                'lateral_reference_mps': 0.20,
                'yaw_reference_radps': 1.20,
                'max_linear_normalized': 0.25,
                'max_lateral_normalized': 0.25,
                'max_yaw_normalized': 0.35,
            }],
        ),
    ])
