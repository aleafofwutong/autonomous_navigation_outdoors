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
        DeclareLaunchArgument('motion_enabled', default_value='false'),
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
        DeclareLaunchArgument(
            'camera_pose_verified', default_value='false'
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
            executable='ribbon_costmap_fuser',
            name='ribbon_costmap_fuser',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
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
                    'max_forward_speed': 0.10,
                    'obstacle_standoff_distance': 2.0,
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
