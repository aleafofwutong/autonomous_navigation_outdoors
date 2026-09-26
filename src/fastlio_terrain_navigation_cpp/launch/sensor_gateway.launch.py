"""Launch the C++ sensor gateway alongside the Python navigation packages."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory(
        'fastlio_terrain_navigation_cpp'
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=package_share + '/config/sensor_gateway.yaml',
        ),
        Node(
            package='fastlio_terrain_navigation_cpp',
            executable='sensor_gateway',
            name='sensor_gateway',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
