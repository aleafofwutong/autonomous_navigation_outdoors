from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = Path(get_package_share_directory("m1_terrain_strategy_switcher")) / "config" / "strategy.yaml"
    config = LaunchConfiguration("config")
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", default_value=str(default_config)),
            Node(
                package="m1_terrain_strategy_switcher",
                executable="strategy_node",
                name="terrain_strategy_switcher",
                output="screen",
                parameters=[config],
            ),
        ]
    )
