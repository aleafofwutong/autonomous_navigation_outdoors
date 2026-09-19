from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gazebo_share = Path(get_package_share_directory('sentry_gazebo'))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(gazebo_share / 'launch' / 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gui': LaunchConfiguration('gazebo_gui'),
            'max_runtime_sec': LaunchConfiguration('max_runtime_sec'),
            'lidar_horizontal_samples': LaunchConfiguration(
                'lidar_horizontal_samples'
            ),
            'lidar_vertical_samples': LaunchConfiguration(
                'lidar_vertical_samples'
            ),
            'lidar_rate_hz': LaunchConfiguration('lidar_rate_hz'),
        }.items(),
    )
    gateway = Node(
        package='sentry_simulation',
        executable='x30_web_control_gateway.py',
        name='x30_web_control_gateway',
        output='screen',
        parameters=[{
            'bind_host': '127.0.0.1',
            'port': ParameterValue(
                LaunchConfiguration('websocket_port'), value_type=int
            ),
            'command_timeout_s': 0.35,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=str(gazebo_share / 'worlds' / 'sentry_room.world'),
        ),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('max_runtime_sec', default_value='1200'),
        DeclareLaunchArgument('websocket_port', default_value='8766'),
        DeclareLaunchArgument('lidar_horizontal_samples', default_value='120'),
        DeclareLaunchArgument('lidar_vertical_samples', default_value='6'),
        DeclareLaunchArgument('lidar_rate_hz', default_value='2.0'),
        gazebo,
        gateway,
    ])
