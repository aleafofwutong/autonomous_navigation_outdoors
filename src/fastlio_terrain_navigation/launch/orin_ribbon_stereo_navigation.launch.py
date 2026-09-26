"""Start the outdoor ribbon stack with head/Orbbec vertical stereo."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                package_share + '/launch/outdoor_ribbon_navigation.launch.py'
            ),
            launch_arguments={
                'ranging_mode': 'stereo',
                'ranger_params_file': (
                    package_share
                    + '/config/ribbon_metric_ranger_stereo.yaml'
                ),
            }.items(),
        ),
    ])

