"""Run Nav2 with red-ribbon costmap constraints and a fail-closed velocity gate."""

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
    terrain_launch = package_share + '/launch/terrain_navigation.launch.py'
    nav_command_topic = '/ribbon_navigation/nav_cmd_vel'
    fused_costmap_topic = '/terrain_map/ribbon_costmap'
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('exploration', default_value='false'),
        DeclareLaunchArgument('explorer_enabled', default_value='true'),
        DeclareLaunchArgument('motion_enabled', default_value='false'),
        DeclareLaunchArgument(
            'robot_description_file',
            default_value=(
                package_share + '/urdf/x30_terrain.urdf.xacro'
            ),
        ),
        DeclareLaunchArgument(
            'mapper_params',
            default_value=package_share + '/config/terrain_mapper.yaml',
        ),
        DeclareLaunchArgument(
            'explorer_params',
            default_value=package_share + '/config/terrain_explorer.yaml',
        ),
        DeclareLaunchArgument(
            'guard_output_cmd_vel_topic',
            default_value='/navigation/dry_run/cmd_vel',
        ),
        DeclareLaunchArgument(
            'input_cloud_topic', default_value='/cloud_registered'
        ),
        DeclareLaunchArgument(
            'input_odometry_topic', default_value='/Odometry'
        ),
        DeclareLaunchArgument(
            'image_topic', default_value='/front_camera/image'
        ),
        DeclareLaunchArgument(
            'camera_info_topic', default_value='/front_camera/camera_info'
        ),
        DeclareLaunchArgument(
            'front_lidar_topic', default_value='/front_lidar'
        ),
        DeclareLaunchArgument('ribbon_height', default_value='0.80'),
        DeclareLaunchArgument('camera_x', default_value='0.0'),
        DeclareLaunchArgument('camera_y', default_value='0.0'),
        DeclareLaunchArgument('camera_height', default_value='0.0'),
        DeclareLaunchArgument('camera_roll_deg', default_value='0.0'),
        DeclareLaunchArgument('camera_pitch_down_deg', default_value='0.0'),
        DeclareLaunchArgument('camera_yaw_deg', default_value='0.0'),
        DeclareLaunchArgument('expected_lane_width', default_value='0.0'),
        DeclareLaunchArgument(
            'camera_pose_verified', default_value='false'
        ),
        DeclareLaunchArgument(
            'require_estop_heartbeat', default_value='true'
        ),
        DeclareLaunchArgument('max_forward_speed', default_value='0.10'),
        DeclareLaunchArgument('nav2_max_linear_speed', default_value='0.16'),
        DeclareLaunchArgument('nav2_min_linear_speed', default_value='-0.08'),
        DeclareLaunchArgument('nav2_linear_velocity_std', default_value='0.08'),
        DeclareLaunchArgument('nav2_max_angular_speed', default_value='0.42'),
        DeclareLaunchArgument('nav2_min_angular_speed', default_value='-0.42'),
        DeclareLaunchArgument(
            'nav2_vision_steering_weight', default_value='0.70'
        ),
        DeclareLaunchArgument(
            'allow_visual_continuation_on_nav_timeout',
            default_value='false',
        ),
        DeclareLaunchArgument(
            'visual_continuation_speed', default_value='0.10'
        ),
        DeclareLaunchArgument('straight_cruise_speed', default_value='0.0'),
        DeclareLaunchArgument(
            'straight_cruise_min_input_speed', default_value='0.0'
        ),
        DeclareLaunchArgument(
            'straight_cruise_max_angular_speed', default_value='0.0'
        ),
        DeclareLaunchArgument(
            'straight_cruise_max_curvature', default_value='0.0'
        ),
        DeclareLaunchArgument(
            'straight_cruise_max_heading_error', default_value='0.0'
        ),
        DeclareLaunchArgument(
            'straight_cruise_max_center_offset', default_value='0.0'
        ),
        DeclareLaunchArgument('terrain_timeout_s', default_value='1.0'),
        DeclareLaunchArgument(
            'allow_camera_lidar_unknown_progress', default_value='false'
        ),
        DeclareLaunchArgument('unknown_progress_speed', default_value='0.10'),
        DeclareLaunchArgument('prediction_horizon', default_value='0.80'),
        DeclareLaunchArgument(
            'boundary_safety_margin', default_value='0.18'
        ),
        DeclareLaunchArgument('terrain_stop_distance', default_value='0.80'),
        DeclareLaunchArgument(
            'allow_terrain_rotation_recovery', default_value='false'
        ),
        DeclareLaunchArgument(
            'terrain_rotation_recovery_horizon', default_value='0.35'
        ),
        DeclareLaunchArgument(
            'terrain_rotation_recovery_max_angular_speed',
            default_value='0.35',
        ),
        DeclareLaunchArgument(
            'standoff_reaction_margin', default_value='0.10'
        ),
        DeclareLaunchArgument(
            'metric_recovery_history_s', default_value='2.0'
        ),
        DeclareLaunchArgument(
            'metric_history_duration_s', default_value='20.0'
        ),
        DeclareLaunchArgument('lidar_timeout_s', default_value='0.50'),
        DeclareLaunchArgument(
            'lidar_outlier_min_neighbors', default_value='3'
        ),
        DeclareLaunchArgument('lidar_obstacle_min_z', default_value='0.12'),
        DeclareLaunchArgument(
            'obstacle_standoff_distance', default_value='2.0'
        ),
        DeclareLaunchArgument(
            'ribbon_observation_ttl_s', default_value='8.0'
        ),
        DeclareLaunchArgument(
            'ribbon_clear_on_invalid', default_value='true'
        ),
        DeclareLaunchArgument(
            'ribbon_fuse_straight_tracks', default_value='true'
        ),
        DeclareLaunchArgument(
            'semantic_straight_line_only', default_value='true'
        ),
        DeclareLaunchArgument(
            'ribbon_pose_time_error_s', default_value='0.10'
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(terrain_launch),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'start_nav2': 'true',
                'rviz': LaunchConfiguration('rviz'),
                'exploration': LaunchConfiguration('exploration'),
                'explorer_enabled': LaunchConfiguration('explorer_enabled'),
                'robot_description_file': LaunchConfiguration(
                    'robot_description_file'
                ),
                'mapper_params': LaunchConfiguration('mapper_params'),
                'explorer_params': LaunchConfiguration('explorer_params'),
                'input_cloud_topic': LaunchConfiguration(
                    'input_cloud_topic'
                ),
                'input_odometry_topic': LaunchConfiguration(
                    'input_odometry_topic'
                ),
                'output_cmd_vel_topic': nav_command_topic,
                'costmap_topic': fused_costmap_topic,
                'nav2_max_linear_speed': LaunchConfiguration(
                    'nav2_max_linear_speed'
                ),
                'nav2_min_linear_speed': LaunchConfiguration(
                    'nav2_min_linear_speed'
                ),
                'nav2_linear_velocity_std': LaunchConfiguration(
                    'nav2_linear_velocity_std'
                ),
                'nav2_max_angular_speed': LaunchConfiguration(
                    'nav2_max_angular_speed'
                ),
                'nav2_min_angular_speed': LaunchConfiguration(
                    'nav2_min_angular_speed'
                ),
            }.items(),
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='ribbon_costmap_fuser',
            name='ribbon_costmap_fuser',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'observation_ttl_s': ParameterValue(
                    LaunchConfiguration('ribbon_observation_ttl_s'),
                    value_type=float,
                ),
                'clear_on_invalid': ParameterValue(
                    LaunchConfiguration('ribbon_clear_on_invalid'),
                    value_type=bool,
                ),
                'fuse_straight_tracks': ParameterValue(
                    LaunchConfiguration('ribbon_fuse_straight_tracks'),
                    value_type=bool,
                ),
                'maximum_pose_time_error_s': ParameterValue(
                    LaunchConfiguration('ribbon_pose_time_error_s'),
                    value_type=float,
                ),
                'perception_valid_topic': '/red_boundary/boundary_valid',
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
                    'command_mode': 'nav2_guard',
                    'input_cmd_vel_topic': nav_command_topic,
                    'output_cmd_vel_topic': LaunchConfiguration(
                        'guard_output_cmd_vel_topic'
                    ),
                    'motion_enabled': ParameterValue(
                        LaunchConfiguration('motion_enabled'), value_type=bool
                    ),
                    'image_topic': LaunchConfiguration('image_topic'),
                    'camera_info_topic': LaunchConfiguration(
                        'camera_info_topic'
                    ),
                    'front_lidar_topic': LaunchConfiguration(
                        'front_lidar_topic'
                    ),
                    'required_lidar_sensors': ['front'],
                    'use_lidar_guard': True,
                    'max_forward_speed': ParameterValue(
                        LaunchConfiguration('max_forward_speed'),
                        value_type=float,
                    ),
                    'nav2_vision_steering_weight': ParameterValue(
                        LaunchConfiguration('nav2_vision_steering_weight'),
                        value_type=float,
                    ),
                    'allow_visual_continuation_on_nav_timeout': ParameterValue(
                        LaunchConfiguration(
                            'allow_visual_continuation_on_nav_timeout'
                        ),
                        value_type=bool,
                    ),
                    'visual_continuation_speed': ParameterValue(
                        LaunchConfiguration('visual_continuation_speed'),
                        value_type=float,
                    ),
                    'straight_cruise_speed': ParameterValue(
                        LaunchConfiguration('straight_cruise_speed'),
                        value_type=float,
                    ),
                    'straight_cruise_min_input_speed': ParameterValue(
                        LaunchConfiguration(
                            'straight_cruise_min_input_speed'
                        ),
                        value_type=float,
                    ),
                    'straight_cruise_max_angular_speed': ParameterValue(
                        LaunchConfiguration(
                            'straight_cruise_max_angular_speed'
                        ),
                        value_type=float,
                    ),
                    'straight_cruise_max_curvature': ParameterValue(
                        LaunchConfiguration(
                            'straight_cruise_max_curvature'
                        ),
                        value_type=float,
                    ),
                    'straight_cruise_max_heading_error': ParameterValue(
                        LaunchConfiguration(
                            'straight_cruise_max_heading_error'
                        ),
                        value_type=float,
                    ),
                    'straight_cruise_max_center_offset': ParameterValue(
                        LaunchConfiguration(
                            'straight_cruise_max_center_offset'
                        ),
                        value_type=float,
                    ),
                    'terrain_timeout_s': ParameterValue(
                        LaunchConfiguration('terrain_timeout_s'),
                        value_type=float,
                    ),
                    'allow_camera_lidar_unknown_progress': ParameterValue(
                        LaunchConfiguration(
                            'allow_camera_lidar_unknown_progress'
                        ),
                        value_type=bool,
                    ),
                    'unknown_progress_speed': ParameterValue(
                        LaunchConfiguration('unknown_progress_speed'),
                        value_type=float,
                    ),
                    'prediction_horizon': ParameterValue(
                        LaunchConfiguration('prediction_horizon'),
                        value_type=float,
                    ),
                    'boundary_safety_margin': ParameterValue(
                        LaunchConfiguration('boundary_safety_margin'),
                        value_type=float,
                    ),
                    'terrain_stop_distance': ParameterValue(
                        LaunchConfiguration('terrain_stop_distance'),
                        value_type=float,
                    ),
                    'allow_terrain_rotation_recovery': ParameterValue(
                        LaunchConfiguration(
                            'allow_terrain_rotation_recovery'
                        ),
                        value_type=bool,
                    ),
                    'terrain_rotation_recovery_horizon': ParameterValue(
                        LaunchConfiguration(
                            'terrain_rotation_recovery_horizon'
                        ),
                        value_type=float,
                    ),
                    'terrain_rotation_recovery_max_angular_speed': (
                        ParameterValue(
                            LaunchConfiguration(
                                'terrain_rotation_recovery_max_angular_speed'
                            ),
                            value_type=float,
                        )
                    ),
                    'standoff_reaction_margin': ParameterValue(
                        LaunchConfiguration('standoff_reaction_margin'),
                        value_type=float,
                    ),
                    'metric_recovery_history_s': ParameterValue(
                        LaunchConfiguration('metric_recovery_history_s'),
                        value_type=float,
                    ),
                    'metric_history_duration_s': ParameterValue(
                        LaunchConfiguration('metric_history_duration_s'),
                        value_type=float,
                    ),
                    'lidar_timeout_s': ParameterValue(
                        LaunchConfiguration('lidar_timeout_s'),
                        value_type=float,
                    ),
                    'lidar_outlier_min_neighbors': ParameterValue(
                        LaunchConfiguration('lidar_outlier_min_neighbors'),
                        value_type=int,
                    ),
                    'lidar_obstacle_min_z': ParameterValue(
                        LaunchConfiguration('lidar_obstacle_min_z'),
                        value_type=float,
                    ),
                    'obstacle_standoff_distance': ParameterValue(
                        LaunchConfiguration('obstacle_standoff_distance'),
                        value_type=float,
                    ),
                    'nominal_speed': 0.10,
                    'minimum_tracking_speed': 0.10,
                    'ribbon_height': ParameterValue(
                        LaunchConfiguration('ribbon_height'), value_type=float
                    ),
                    'camera_x': ParameterValue(
                        LaunchConfiguration('camera_x'), value_type=float
                    ),
                    'camera_y': ParameterValue(
                        LaunchConfiguration('camera_y'), value_type=float
                    ),
                    'camera_height': ParameterValue(
                        LaunchConfiguration('camera_height'), value_type=float
                    ),
                    'camera_roll_deg': ParameterValue(
                        LaunchConfiguration('camera_roll_deg'), value_type=float
                    ),
                    'camera_pitch_down_deg': ParameterValue(
                        LaunchConfiguration('camera_pitch_down_deg'),
                        value_type=float,
                    ),
                    'camera_yaw_deg': ParameterValue(
                        LaunchConfiguration('camera_yaw_deg'), value_type=float
                    ),
                    'expected_lane_width': ParameterValue(
                        LaunchConfiguration('expected_lane_width'),
                        value_type=float,
                    ),
                    'semantic_straight_line_only': ParameterValue(
                        LaunchConfiguration('semantic_straight_line_only'),
                        value_type=bool,
                    ),
                    'camera_pose_verified': ParameterValue(
                        LaunchConfiguration('camera_pose_verified'),
                        value_type=bool,
                    ),
                    'require_estop_heartbeat': ParameterValue(
                        LaunchConfiguration('require_estop_heartbeat'),
                        value_type=bool,
                    ),
                },
            ],
        ),
    ])
