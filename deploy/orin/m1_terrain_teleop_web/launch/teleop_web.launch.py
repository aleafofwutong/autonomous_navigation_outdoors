import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('m1_terrain_teleop_web')
    default_config = os.path.join(share, 'config', 'teleop_web.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'python_executable',
            default_value=os.environ.get('M1_TELEOP_PYTHON', sys.executable)),
        DeclareLaunchArgument('config', default_value=default_config),
        # Run under the declared interpreter so the independent venv
        # (fastapi/uvicorn/websockets) is actually used; merely sourcing it is
        # not enough because ros2 run keeps the system shebang.
        ExecuteProcess(cmd=[
            LaunchConfiguration('python_executable'), '-m', 'm1_terrain_teleop_web.main',
            '--ros-args', '--params-file', LaunchConfiguration('config')]),
    ])
