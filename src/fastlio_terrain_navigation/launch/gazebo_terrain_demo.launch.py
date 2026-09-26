"""Run Gazebo Classic, X30, 3D lidar, terrain mapping and Nav2."""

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
from launch.conditions import IfCondition, UnlessCondition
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
    for name in (
        'gui',
        'rviz',
        'exploration',
        'start_nav2',
        'synthetic_sensor',
        'web_control',
    ):
        parse_launch_boolean(LaunchConfiguration(name).perform(context), name)
    acquire_process_lock('gazebo_demo')
    acquire_process_lock('navigation_pipeline')
    return []


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')
    gazebo_share = get_package_share_directory('gazebo_ros')
    world = package_share + '/worlds/terrain_exploration.world'
    robot_description = package_share + '/urdf/x30_gazebo.urdf.xacro'
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    exploration = LaunchConfiguration('exploration')
    start_nav2 = LaunchConfiguration('start_nav2')
    synthetic_sensor = LaunchConfiguration('synthetic_sensor')
    web_control = LaunchConfiguration('web_control')

    spawn_x30 = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_x30',
        output='screen',
        prefix='/usr/bin/python3',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'x30',
            '-x', '-6.0',
            '-y', '0.0',
            '-z', '0.02',
        ],
    )
    gazebo_motion_bridge = Node(
        package='fastlio_terrain_navigation',
        executable='gazebo_motion_bridge',
        name='gazebo_motion_bridge',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    def _after_spawn(event, _context):
        if event.returncode == 0:
            return [gazebo_motion_bridge]
        return [
            LogInfo(msg='ERROR: X30 spawn failed; shutting down terrain demo'),
            EmitEvent(
                event=Shutdown(reason='X30 spawn failed with exit code %d'
                               % event.returncode)
            ),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('exploration', default_value='true'),
        DeclareLaunchArgument('start_nav2', default_value='true'),
        DeclareLaunchArgument('synthetic_sensor', default_value='true'),
        DeclareLaunchArgument('web_control', default_value='false'),
        DeclareLaunchArgument('explorer_enabled', default_value='true'),
        DeclareLaunchArgument('output_cmd_vel_topic', default_value='/cmd_vel'),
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
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                package_share + '/launch/terrain_navigation.launch.py'
            ),
            launch_arguments={
                'robot_description_file': robot_description,
                'simulation': 'false',
                'use_sim_time': 'true',
                'rviz': rviz,
                'start_nav2': start_nav2,
                'exploration': exploration,
                'explorer_enabled': LaunchConfiguration('explorer_enabled'),
                'output_cmd_vel_topic': LaunchConfiguration('output_cmd_vel_topic'),
            }.items(),
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='simulation_command_gate',
            name='simulation_command_gate',
            output='screen',
            condition=IfCondition(web_control),
            parameters=[{'use_sim_time': True}],
        ),
        spawn_x30,
        Node(
            package='fastlio_terrain_navigation',
            executable='registered_cloud_bridge',
            name='registered_cloud_bridge',
            output='screen',
            condition=UnlessCondition(synthetic_sensor),
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='registered_cloud_bridge',
            name='gazebo_registered_cloud_visualizer',
            output='screen',
            condition=IfCondition(synthetic_sensor),
            parameters=[{
                'use_sim_time': True,
                'output_topic': '/gazebo/registered_points',
            }],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='gazebo_terrain_sensor',
            name='gazebo_terrain_sensor',
            output='screen',
            condition=IfCondition(synthetic_sensor),
            parameters=[{'use_sim_time': True}],
        ),
        RegisterEventHandler(
            OnProcessExit(target_action=spawn_x30, on_exit=_after_spawn)
        ),
    ])
