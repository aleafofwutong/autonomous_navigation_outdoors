"""Run Gazebo Classic, X30, 3D lidar, terrain mapping and Nav2."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('exploration', default_value='true'),
        DeclareLaunchArgument('start_nav2', default_value='true'),
        DeclareLaunchArgument('synthetic_sensor', default_value='true'),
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
            }.items(),
        ),
        Node(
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
        ),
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
        Node(
            package='fastlio_terrain_navigation',
            executable='gazebo_motion_bridge',
            name='gazebo_motion_bridge',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
    ])
