"""Run the fail-closed red-ribbon follower in a flat Gazebo course."""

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
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from fastlio_terrain_navigation.launch_guard import (
    acquire_process_lock,
    parse_launch_boolean,
)


def _prepare_launch(context):
    for name in ('gui', 'motion_enabled'):
        parse_launch_boolean(LaunchConfiguration(name).perform(context), name)
    acquire_process_lock('gazebo_demo')
    return []


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')
    gazebo_share = get_package_share_directory('gazebo_ros')
    world = package_share + '/worlds/red_boundary_course.world'
    urdf = package_share + '/urdf/x30_gazebo.urdf.xacro'
    params = package_share + '/config/red_boundary_follower.yaml'
    gui = LaunchConfiguration('gui')
    motion_enabled = LaunchConfiguration('motion_enabled')
    initial_x = LaunchConfiguration('initial_x')
    initial_y = LaunchConfiguration('initial_y')
    initial_yaw = LaunchConfiguration('initial_yaw')
    command_topic = '/red_boundary/sim_cmd_vel'

    robot_description = ParameterValue(
        Command(['xacro ', urdf, ' enable_lidar:=false']), value_type=str
    )
    spawn_x30 = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_red_boundary_x30',
        output='screen',
        prefix='/usr/bin/python3',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'x30',
            '-x', initial_x,
            '-y', initial_y,
            '-z', '0.0',
            '-Y', initial_yaw,
        ],
    )
    motion_bridge = Node(
        package='fastlio_terrain_navigation',
        executable='gazebo_motion_bridge',
        name='red_boundary_motion_bridge',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'cmd_vel_topic': command_topic,
            'initial_x': ParameterValue(initial_x, value_type=float),
            'initial_y': ParameterValue(initial_y, value_type=float),
            'initial_yaw': ParameterValue(initial_yaw, value_type=float),
            'flat_terrain': False,
            'terrain_profile': 'red_boundary_course',
        }],
    )

    def _after_spawn(event, _context):
        if event.returncode == 0:
            return [motion_bridge]
        return [
            LogInfo(msg='ERROR: X30 spawn failed; stopping ribbon demo'),
            EmitEvent(event=Shutdown(reason='X30 spawn failed')),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('motion_enabled', default_value='true'),
        DeclareLaunchArgument('initial_x', default_value='-6.0'),
        DeclareLaunchArgument('initial_y', default_value='0.30'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        OpaqueFunction(function=_prepare_launch),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                gazebo_share + '/launch/gazebo.launch.py'
            ),
            launch_arguments={
                'gui': gui,
                'world': world,
                'verbose': 'false',
            }.items(),
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='red_boundary_robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'robot_description': robot_description,
            }],
        ),
        spawn_x30,
        Node(
            package='fastlio_terrain_navigation',
            executable='red_boundary_follower',
            name='red_boundary_follower',
            output='screen',
            parameters=[
                params,
                {
                    'use_sim_time': True,
                    'image_topic': '/red_boundary_camera/image_raw',
                    'camera_info_topic': (
                        '/red_boundary_camera/camera_info'
                    ),
                    'odometry_topic': '/Odometry',
                    'output_cmd_vel_topic': command_topic,
                    'motion_enabled': ParameterValue(
                        motion_enabled, value_type=bool
                    ),
                    'image_timeout_s': 1.0,
                    'nominal_speed': 0.30,
                    'lateral_gain': 1.50,
                    'heading_gain': 0.25,
                    'curvature_gain': 0.20,
                    'expected_lane_width': 2.0,
                    'use_terrain_guard': False,
                    'camera_pose_verified': True,
                    'camera_x': 0.62,
                    'camera_y': 0.0,
                    'camera_height': 0.80,
                    'camera_roll_deg': 0.0,
                    'camera_pitch_down_deg': -10.0,
                    'camera_yaw_deg': 0.0,
                },
            ],
        ),
        RegisterEventHandler(
            OnProcessExit(target_action=spawn_x30, on_exit=_after_spawn)
        ),
    ])
