"""Standalone FAST-LIO terrain mapping, Nav2, X30 model and RViz launch."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from fastlio_terrain_navigation.launch_guard import (
    acquire_process_lock,
    parse_launch_boolean,
)


def _prepare_launch(context):
    for name in (
        'use_sim_time',
        'simulation',
        'start_nav2',
        'rviz',
        'exploration',
    ):
        parse_launch_boolean(LaunchConfiguration(name).perform(context), name)
    acquire_process_lock('navigation_pipeline')
    return []


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')
    xacro_file = package_share + '/urdf/x30_terrain.urdf.xacro'
    mapper_params = package_share + '/config/terrain_mapper.yaml'
    explorer_params = package_share + '/config/terrain_explorer.yaml'
    nav2_params = package_share + '/config/nav2_params.yaml'
    rviz_config = package_share + '/rviz/terrain_navigation.rviz'
    use_sim_time = LaunchConfiguration('use_sim_time')
    simulation = LaunchConfiguration('simulation')
    start_nav2 = LaunchConfiguration('start_nav2')
    start_rviz = LaunchConfiguration('rviz')
    exploration = LaunchConfiguration('exploration')
    robot_description_file = LaunchConfiguration('robot_description_file')
    robot_description = ParameterValue(
        Command(['xacro ', robot_description_file]), value_type=str
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('simulation', default_value='false'),
        DeclareLaunchArgument('start_nav2', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('exploration', default_value='false'),
        DeclareLaunchArgument(
            'robot_description_file', default_value=xacro_file
        ),
        DeclareLaunchArgument('mapper_params', default_value=mapper_params),
        DeclareLaunchArgument(
            'explorer_params', default_value=explorer_params
        ),
        DeclareLaunchArgument('nav2_params', default_value=nav2_params),
        OpaqueFunction(function=_prepare_launch),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'robot_description': robot_description,
            }],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='terrain_simulator',
            name='terrain_simulator',
            output='screen',
            condition=IfCondition(simulation),
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='fastlio_pose_bridge',
            name='fastlio_pose_bridge',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='terrain_mapper',
            name='terrain_mapper',
            output='screen',
            parameters=[
                LaunchConfiguration('mapper_params'),
                {'use_sim_time': use_sim_time},
            ],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='terrain_path_projector',
            name='terrain_path_projector',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='terrain_explorer',
            name='terrain_explorer',
            output='screen',
            condition=IfCondition(exploration),
            parameters=[
                LaunchConfiguration('explorer_params'),
                {'use_sim_time': use_sim_time},
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                package_share + '/launch/nav2_stack.launch.py'
            ),
            condition=IfCondition(start_nav2),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'params_file': LaunchConfiguration('nav2_params'),
            }.items(),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            condition=IfCondition(start_rviz),
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
