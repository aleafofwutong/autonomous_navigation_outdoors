"""Start terrain perception without any navigation or motion command nodes."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from fastlio_terrain_navigation.launch_guard import (
    acquire_process_lock,
    parse_launch_boolean,
)


def _prepare_launch(context):
    for name in ('use_sim_time', 'publish_grid_map'):
        parse_launch_boolean(LaunchConfiguration(name).perform(context), name)
    # Share the navigation lock so a full stack cannot start over this mapper.
    acquire_process_lock('navigation_pipeline')
    return []


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')
    mapper_params = package_share + '/config/terrain_mapper.yaml'
    use_sim_time = ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool
    )
    publish_grid_map = ParameterValue(
        LaunchConfiguration('publish_grid_map'), value_type=bool
    )
    input_cloud_topic = LaunchConfiguration('input_cloud_topic')
    input_odometry_topic = LaunchConfiguration('input_odometry_topic')
    map_frame = LaunchConfiguration('map_frame')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('publish_grid_map', default_value='false'),
        DeclareLaunchArgument(
            'input_cloud_topic', default_value='/cloud_registered'
        ),
        DeclareLaunchArgument(
            'input_odometry_topic', default_value='/Odometry'
        ),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('mapper_params', default_value=mapper_params),
        OpaqueFunction(function=_prepare_launch),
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
    ])
