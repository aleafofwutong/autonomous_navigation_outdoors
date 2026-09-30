"""Run camera-lidar fused exploration on the ribbon turn and ramp course."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from fastlio_terrain_navigation.launch_guard import (
    acquire_process_lock,
    parse_launch_boolean,
)


def _prepare_launch(context):
    for name in ('gui', 'rviz', 'web_control'):
        parse_launch_boolean(LaunchConfiguration(name).perform(context), name)
    acquire_process_lock('gazebo_demo')
    return []


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')
    gazebo_share = get_package_share_directory('gazebo_ros')
    world = package_share + '/worlds/red_boundary_course.world'
    robot_description = package_share + '/urdf/x30_gazebo.urdf.xacro'
    mapper_params = (
        package_share + '/config/terrain_mapper_ribbon_course.yaml'
    )
    explorer_params = (
        package_share + '/config/terrain_explorer_ribbon_course.yaml'
    )
    spawn_x30 = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_ribbon_exploration_x30',
        output='screen',
        prefix='/usr/bin/python3',
        arguments=[
            '-topic', 'robot_description', '-entity', 'x30',
            '-x', '-6.0', '-y', '0.0', '-z', '0.02', '-Y', '0.0',
        ],
    )
    motion_bridge = Node(
        package='fastlio_terrain_navigation',
        executable='gazebo_motion_bridge',
        name='gazebo_motion_bridge',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'cmd_vel_topic': '/cmd_vel',
            'initial_x': -6.0,
            'initial_y': 0.0,
            'initial_yaw': 0.0,
            'flat_terrain': False,
            'terrain_profile': 'red_boundary_course',
            'max_linear_speed': 1.0,
        }],
    )

    def _after_spawn(event, _context):
        if event.returncode == 0:
            return [motion_bridge]
        return [
            LogInfo(msg='ERROR: X30 spawn failed; stopping ribbon exploration'),
            EmitEvent(event=Shutdown(reason='X30 spawn failed')),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('web_control', default_value='false'),
        DeclareLaunchArgument('explorer_enabled', default_value='true'),
        OpaqueFunction(function=_prepare_launch),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                gazebo_share + '/launch/gazebo.launch.py'
            ),
            launch_arguments={
                'gui': LaunchConfiguration('gui'),
                'world': world,
                'verbose': 'false',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                package_share + '/launch/ribbon_terrain_navigation.launch.py'
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'rviz': LaunchConfiguration('rviz'),
                'exploration': 'true',
                'explorer_enabled': LaunchConfiguration('explorer_enabled'),
                'motion_enabled': 'true',
                'guard_output_cmd_vel_topic': (
                    '/navigation/sim/dry_run/cmd_vel'
                ),
                'input_cloud_topic': '/cloud_registered',
                'input_odometry_topic': '/Odometry',
                'image_topic': '/red_boundary_camera/image_raw',
                'camera_info_topic': '/red_boundary_camera/camera_info',
                'front_lidar_topic': '/gazebo/points',
                'ribbon_height': '1.20',
                'camera_x': '0.62',
                'camera_y': '0.0',
                'camera_height': '0.80',
                'camera_roll_deg': '0.0',
                'camera_pitch_down_deg': '-10.0',
                'camera_yaw_deg': '0.0',
                'expected_lane_width': '2.0',
                'camera_pose_verified': 'true',
                'require_estop_heartbeat': 'false',
                'max_forward_speed': '1.0',
                'nav2_max_linear_speed': '1.0',
                # Head-camera guarding cannot verify reverse motion. Do not
                # let MPPI spend samples on commands the safety gate rejects.
                'nav2_min_linear_speed': '0.0',
                'nav2_linear_velocity_std': '0.50',
                'nav2_max_angular_speed': '0.80',
                'nav2_min_angular_speed': '-0.80',
                'nav2_vision_steering_weight': '0.85',
                'allow_visual_continuation_on_nav_timeout': 'true',
                'visual_continuation_speed': '0.30',
                # Reach the requested 1 m/s on a verified straight corridor,
                # while leaving MPPI in full control near bends and goals.
                'straight_cruise_speed': '1.0',
                'straight_cruise_min_input_speed': '0.60',
                'straight_cruise_max_angular_speed': '0.06',
                'straight_cruise_max_curvature': '0.05',
                'straight_cruise_max_heading_error': '0.08',
                'straight_cruise_max_center_offset': '0.10',
                'terrain_timeout_s': '2.0',
                'allow_camera_lidar_unknown_progress': 'true',
                'unknown_progress_speed': '1.0',
                'prediction_horizon': '1.25',
                # The 2 m course leaves 16-17 cm at the body corner while
                # entering the bend. Terrain/ribbon footprint collision stays
                # fail-closed; this margin only removes a premature soft stop.
                'boundary_safety_margin': '0.10',
                'terrain_stop_distance': '0.80',
                'allow_terrain_rotation_recovery': 'true',
                'terrain_rotation_recovery_horizon': '0.35',
                'terrain_rotation_recovery_max_angular_speed': '0.35',
                'standoff_reaction_margin': '0.25',
                'metric_recovery_history_s': '2.5',
                'metric_history_duration_s': '120.0',
                'lidar_timeout_s': '1.5',
                'lidar_outlier_min_neighbors': '5',
                'lidar_obstacle_min_z': '0.25',
                'obstacle_standoff_distance': '0.80',
                'ribbon_observation_ttl_s': '300.0',
                'ribbon_clear_on_invalid': 'false',
                'ribbon_fuse_straight_tracks': 'false',
                'semantic_straight_line_only': 'false',
                # Camera processing is delayed by about 0.3 s under Gazebo
                # load. The stamped pose is still selected from history.
                'ribbon_pose_time_error_s': '0.50',
                'robot_description_file': robot_description,
                'mapper_params': mapper_params,
                'explorer_params': explorer_params,
            }.items(),
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='simulation_command_gate',
            name='simulation_command_gate',
            output='screen',
            condition=IfCondition(LaunchConfiguration('web_control')),
            parameters=[{
                'use_sim_time': True,
                'max_linear_mps': 1.0,
            }],
        ),
        spawn_x30,
        Node(
            package='fastlio_terrain_navigation',
            executable='gazebo_terrain_sensor',
            name='gazebo_terrain_sensor',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'terrain_profile': 'red_boundary_course',
                'sensor_range': 7.0,
                'surface_spacing': 0.10,
            }],
        ),
        RegisterEventHandler(
            OnProcessExit(target_action=spawn_x30, on_exit=_after_spawn)
        ),
    ])
