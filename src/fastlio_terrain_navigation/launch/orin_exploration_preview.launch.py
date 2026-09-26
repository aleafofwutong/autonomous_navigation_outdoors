"""Real M1 terrain exploration with a disabled-by-default command gate."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')
    cpp_package_share = get_package_share_directory(
        'fastlio_terrain_navigation_cpp'
    )
    mapper_params = package_share + '/config/terrain_mapper.yaml'
    explorer_params = package_share + '/config/terrain_explorer.yaml'
    nav2_params = package_share + '/config/nav2_params.yaml'
    red_boundary_params = package_share + '/config/red_boundary_follower.yaml'
    perception_params = (
        cpp_package_share + '/config/terrain_perception.yaml'
    )
    map_frame = LaunchConfiguration('map_frame')
    base_frame = LaunchConfiguration('base_frame')
    odometry_topic = LaunchConfiguration('odometry_topic')
    front_lidar_topic = LaunchConfiguration('front_lidar_topic')
    exploration = LaunchConfiguration('exploration')
    ribbon_lidar_extrinsics_verified = LaunchConfiguration(
        'ribbon_lidar_extrinsics_verified'
    )
    nav_namespace = LaunchConfiguration('nav_namespace')
    navigation_action = PathJoinSubstitution([
        '/', nav_namespace, 'navigate_to_pose',
    ])
    spin_action = PathJoinSubstitution(['/', nav_namespace, 'spin'])
    registered_cloud_topic = '/navigation/front_cloud_registered'
    fused_costmap_topic = '/terrain_map/ribbon_costmap'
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
        DeclareLaunchArgument(
            'ribbon_lidar_extrinsics_verified', default_value='false'
        ),
        DeclareLaunchArgument('nav_namespace', default_value='m1_nav'),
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
            package='fastlio_terrain_navigation_cpp',
            executable='semantic_cloud_register',
            name='orin_front_lidar_registration',
            output='screen',
            parameters=[perception_params, {
                'input_cloud_topic': front_lidar_topic,
                'odometry_topic': odometry_topic,
                'output_cloud_topic': registered_cloud_topic,
                'output_odometry_topic': '/navigation/odometry_3d',
                'map_frame': map_frame,
                'sensor_translation': [0.36615, 0.0, 0.0],
                'sensor_rotation_xyzw': [
                    0.0, 0.707106781187, 0.0, 0.707106781187,
                ],
                'maximum_output_rate_hz': 10.0,
                'pose_history_duration_s': 3.0,
                'maximum_pose_time_error_s': 0.10,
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
                    'publish_grid_map': True,
                    'publish_grid_map_every_n_clouds': 10,
                    'ribbon_mask_topic': '/terrain_map/ribbon_mask',
                },
            ],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='terrain_path_projector',
            name='terrain_path_projector',
            output='screen',
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='compressed_image_relay',
            name='front_camera_decompressor',
            output='screen',
            parameters=[
                {
                    'input_topic': '/remote/front_camera/image_compressed',
                    'output_topic': '/front_camera/image',
                },
            ],
        ),
        Node(
            package='fastlio_terrain_navigation_cpp',
            executable='ribbon_lidar_fusion',
            name='ribbon_lidar_fusion',
            output='screen',
            parameters=[perception_params, {
                'lidar_topic': front_lidar_topic,
                'camera_info_topic': '/remote/front_camera/camera_info',
                'base_frame': base_frame,
                'extrinsics_verified': ParameterValue(
                    ribbon_lidar_extrinsics_verified, value_type=bool
                ),
            }],
        ),
        Node(
            package='fastlio_terrain_navigation_cpp',
            executable='local_terrain_map',
            name='local_terrain_map',
            output='screen',
            parameters=[perception_params, {
                'input_cloud_topic': registered_cloud_topic,
                'odometry_topic': odometry_topic,
                'map_frame': map_frame,
                'base_frame': base_frame,
            }],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='compressed_image_relay',
            name='rear_camera_decompressor',
            output='screen',
            parameters=[
                {
                    'input_topic': '/remote/rear_camera/image_compressed',
                    'output_topic': '/rear_camera/image_remote',
                },
            ],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='red_boundary_follower',
            name='red_boundary_follower',
            output='screen',
            parameters=[
                red_boundary_params,
                {
                    'image_topic': '/front_camera/image',
                    'camera_info_topic': '/front_camera/camera_info',
                    'output_cmd_vel_topic': (
                        '/navigation/ribbon_preview/cmd_vel'
                    ),
                    'terrain_costmap_topic': '/terrain_map/costmap',
                    'odometry_topic': odometry_topic,
                    'command_mode': 'follow',
                    'motion_enabled': False,
                    'use_terrain_guard': False,
                    'use_lidar_guard': False,
                    'required_lidar_sensors': ['front'],
                    'require_estop_heartbeat': True,
                    'require_camera_info': False,
                    # Metric driving remains disabled without calibration.
                    # The map-only red layer ranges the known 4 cm tape from
                    # its image thickness and never publishes robot motion.
                    'camera_pose_verified': False,
                    'publish_metric_boundaries': True,
                    'processing_width': 640,
                    'opencv_threads': 1,
                    'horizontal_fov_deg': 90.0,
                    'camera_x': 0.30,
                    'camera_y': 0.0,
                    'camera_height': 0.65,
                    'camera_roll_deg': 0.0,
                    'camera_pitch_down_deg': 0.0,
                    'camera_yaw_deg': 0.0,
                    'ribbon_height': 0.80,
                    'semantic_ribbon_width': 0.04,
                    'semantic_maximum_tracks': 1,
                    'semantic_straight_line_only': True,
                    'base_frame': base_frame,
                },
            ],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='red_boundary_follower',
            name='rear_red_boundary_follower',
            output='screen',
            parameters=[
                red_boundary_params,
                {
                    'image_topic': '/rear_camera/image_remote',
                    'camera_info_topic': '/rear_camera/camera_info',
                    'output_cmd_vel_topic': (
                        '/navigation/rear_ribbon_preview/cmd_vel'
                    ),
                    'terrain_costmap_topic': '/terrain_map/costmap',
                    'odometry_topic': odometry_topic,
                    'command_mode': 'follow',
                    'motion_enabled': False,
                    'use_terrain_guard': False,
                    'use_lidar_guard': False,
                    'required_lidar_sensors': ['front'],
                    'require_estop_heartbeat': True,
                    'require_camera_info': False,
                    'camera_pose_verified': False,
                    'publish_metric_boundaries': True,
                    'processing_width': 640,
                    'opencv_threads': 1,
                    'horizontal_fov_deg': 90.0,
                    'camera_x': -0.30,
                    'camera_y': 0.0,
                    'camera_height': 0.65,
                    'camera_roll_deg': 0.0,
                    'camera_pitch_down_deg': 0.0,
                    'camera_yaw_deg': 180.0,
                    'ribbon_height': 0.80,
                    'semantic_ribbon_width': 0.04,
                    'semantic_maximum_tracks': 1,
                    'semantic_straight_line_only': True,
                    'base_frame': base_frame,
                },
            ],
            remappings=[
                ('/red_boundary/tracking_valid',
                 '/red_boundary/rear/tracking_valid'),
                ('/red_boundary/perception_valid',
                 '/red_boundary/rear/perception_valid'),
                ('/red_boundary/boundary_valid',
                 '/red_boundary/rear/boundary_valid'),
                ('/red_boundary/status', '/red_boundary/rear/status'),
                ('/red_boundary/mask', '/red_boundary/rear/mask'),
                ('/red_boundary/debug_image',
                 '/red_boundary/rear/debug_image'),
                ('/red_boundary/annotated_image',
                 '/red_boundary/rear/annotated_image'),
                ('/red_boundary/planned_path',
                 '/red_boundary/rear/planned_path'),
                ('/red_boundary/boundary_cloud',
                 '/red_boundary/rear/boundary_cloud'),
            ],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='ribbon_costmap_fuser',
            name='ribbon_costmap_fuser',
            output='screen',
            parameters=[{
                'terrain_costmap_topic': '/terrain_map/costmap',
                'boundary_cloud_topic': '/red_boundary/boundary_cloud',
                'perception_valid_topic': '/red_boundary/boundary_valid',
                'additional_boundary_cloud_topics': [
                    '/red_boundary/rear/boundary_cloud',
                    '/red_boundary/lidar_fused_cloud',
                ],
                'additional_perception_valid_topics': [
                    '/red_boundary/rear/boundary_valid',
                    '/red_boundary/lidar_fusion_valid',
                ],
                'source_mask_topics': [
                    '/terrain_map/ribbon_front_mask',
                    '/terrain_map/ribbon_rear_mask',
                    '/terrain_map/ribbon_lidar_mask',
                ],
                'odometry_topic': odometry_topic,
                'output_costmap_topic': fused_costmap_topic,
                'output_mask_topic': '/terrain_map/ribbon_mask',
                'map_frame': map_frame,
                'base_frame': base_frame,
                'pose_history_duration_s': 3.0,
                'maximum_pose_time_error_s': 0.10,
                'observation_ttl_s': 0.0,
                'clear_on_invalid': False,
                'minimum_observation_period_s': 0.50,
                'maximum_observations': 500,
                'maximum_track_models_per_source': 1,
                'boundary_thickness_m': 0.12,
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                package_share + '/launch/nav2_stack.launch.py'),
            launch_arguments={
                'use_sim_time': 'false',
                'params_file': rewritten_nav2_params,
                'namespace': nav_namespace,
                # Nav2 always writes to this intermediate topic. The separate
                # command gate is the only route to the real strategy input.
                'output_cmd_vel_topic': dry_run_cmd_topic,
                'costmap_topic': fused_costmap_topic,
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
                    'costmap_topic': fused_costmap_topic,
                    'odometry_topic': odometry_topic,
                    'action_name': navigation_action,
                    'spin_action_name': spin_action,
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
