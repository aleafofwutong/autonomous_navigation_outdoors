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
        'publish_robot_state',
        'publish_grid_map',
        'start_local_map',
    ):
        parse_launch_boolean(LaunchConfiguration(name).perform(context), name)
    acquire_process_lock('navigation_pipeline')
    return []


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')
    cpp_package_share = get_package_share_directory(
        'fastlio_terrain_navigation_cpp'
    )
    xacro_file = package_share + '/urdf/x30_terrain.urdf.xacro'
    mapper_params = package_share + '/config/terrain_mapper.yaml'
    explorer_params = package_share + '/config/terrain_explorer.yaml'
    nav2_params = package_share + '/config/nav2_params.yaml'
    local_map_params = (
        cpp_package_share + '/config/terrain_perception.yaml'
    )
    rviz_config = package_share + '/rviz/terrain_navigation.rviz'
    use_sim_time = LaunchConfiguration('use_sim_time')
    simulation = LaunchConfiguration('simulation')
    start_nav2 = LaunchConfiguration('start_nav2')
    start_rviz = LaunchConfiguration('rviz')
    exploration = LaunchConfiguration('exploration')
    explorer_enabled = ParameterValue(
        LaunchConfiguration('explorer_enabled'), value_type=bool
    )
    publish_robot_state = LaunchConfiguration('publish_robot_state')
    publish_grid_map = ParameterValue(
        LaunchConfiguration('publish_grid_map'), value_type=bool
    )
    start_local_map = LaunchConfiguration('start_local_map')
    input_cloud_topic = LaunchConfiguration('input_cloud_topic')
    input_odometry_topic = LaunchConfiguration('input_odometry_topic')
    map_frame = LaunchConfiguration('map_frame')
    base_frame = LaunchConfiguration('base_frame')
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
        DeclareLaunchArgument('explorer_enabled', default_value='true'),
        DeclareLaunchArgument('publish_robot_state', default_value='true'),
        DeclareLaunchArgument('publish_grid_map', default_value='true'),
        DeclareLaunchArgument('start_local_map', default_value='true'),
        DeclareLaunchArgument(
            'input_cloud_topic', default_value='/cloud_registered'
        ),
        DeclareLaunchArgument(
            'input_odometry_topic', default_value='/Odometry'
        ),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('base_frame', default_value='base_footprint'),
        DeclareLaunchArgument(
            'output_cmd_vel_topic', default_value='/cmd_vel'
        ),
        DeclareLaunchArgument(
            'costmap_topic', default_value='/terrain_map/costmap'
        ),
        DeclareLaunchArgument(
            'robot_description_file', default_value=xacro_file
        ),
        DeclareLaunchArgument('mapper_params', default_value=mapper_params),
        DeclareLaunchArgument(
            'explorer_params', default_value=explorer_params
        ),
        DeclareLaunchArgument('nav2_params', default_value=nav2_params),
        DeclareLaunchArgument('nav2_max_linear_speed', default_value='0.16'),
        DeclareLaunchArgument('nav2_min_linear_speed', default_value='-0.08'),
        DeclareLaunchArgument('nav2_linear_velocity_std', default_value='0.08'),
        DeclareLaunchArgument('nav2_max_angular_speed', default_value='0.42'),
        DeclareLaunchArgument('nav2_min_angular_speed', default_value='-0.42'),
        OpaqueFunction(function=_prepare_launch),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            condition=IfCondition(publish_robot_state),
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
            parameters=[{
                'use_sim_time': use_sim_time,
                'input_topic': input_odometry_topic,
                'map_frame': map_frame,
            }],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='terrain_mapper',
            name='terrain_mapper',
            output='screen',
            parameters=[
                LaunchConfiguration('mapper_params'),
                {
                    'use_sim_time': use_sim_time,
                    'input_cloud_topic': input_cloud_topic,
                    'map_frame': map_frame,
                    'publish_grid_map': publish_grid_map,
                },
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
            package='fastlio_terrain_navigation_cpp',
            executable='local_terrain_map',
            name='local_terrain_map',
            output='screen',
            condition=IfCondition(start_local_map),
            parameters=[
                local_map_params,
                {
                    'use_sim_time': use_sim_time,
                    'input_cloud_topic': input_cloud_topic,
                    'odometry_topic': '/terrain/odometry_3d',
                    'map_frame': map_frame,
                    'base_frame': base_frame,
                },
            ],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='terrain_explorer',
            name='terrain_explorer',
            output='screen',
            condition=IfCondition(exploration),
            parameters=[
                LaunchConfiguration('explorer_params'),
                {'use_sim_time': use_sim_time, 'enabled': explorer_enabled},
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
                'output_cmd_vel_topic': LaunchConfiguration(
                    'output_cmd_vel_topic'
                ),
                'costmap_topic': LaunchConfiguration('costmap_topic'),
                'max_linear_speed': LaunchConfiguration(
                    'nav2_max_linear_speed'
                ),
                'min_linear_speed': LaunchConfiguration(
                    'nav2_min_linear_speed'
                ),
                'linear_velocity_std': LaunchConfiguration(
                    'nav2_linear_velocity_std'
                ),
                'max_angular_speed': LaunchConfiguration(
                    'nav2_max_angular_speed'
                ),
                'min_angular_speed': LaunchConfiguration(
                    'nav2_min_angular_speed'
                ),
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
