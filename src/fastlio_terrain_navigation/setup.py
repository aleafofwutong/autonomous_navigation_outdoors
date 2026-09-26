from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'fastlio_terrain_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name, ['README.md']),
        (os.path.join('share', package_name, 'behavior_trees'), glob('behavior_trees/*.xml')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TsingYun-RoboMaster',
    maintainer_email='TODO@example.com',
    description='Standalone FAST-LIO 2.5D terrain mapping and Nav2 navigation.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fastlio_pose_bridge = fastlio_terrain_navigation.fastlio_pose_bridge:main',
            'terrain_mapper = fastlio_terrain_navigation.terrain_mapper:main',
            'terrain_path_projector = fastlio_terrain_navigation.terrain_path_projector:main',
            'terrain_simulator = fastlio_terrain_navigation.terrain_simulator:main',
            'terrain_explorer = fastlio_terrain_navigation.terrain_explorer:main',
            'registered_cloud_bridge = fastlio_terrain_navigation.registered_cloud_bridge:main',
            'gazebo_terrain_sensor = fastlio_terrain_navigation.gazebo_terrain_sensor:main',
            'gazebo_motion_bridge = fastlio_terrain_navigation.gazebo_motion_bridge:main',
            'bag_lidar_bridge = fastlio_terrain_navigation.bag_lidar_bridge:main',
            'compressed_image_relay = fastlio_terrain_navigation.compressed_image_relay:main',
            'red_boundary_follower = fastlio_terrain_navigation.red_boundary_follower:main',
            'ribbon_metric_ranger = fastlio_terrain_navigation.ribbon_metric_ranger:main',
            'ribbon_costmap_fuser = fastlio_terrain_navigation.ribbon_costmap_fuser:main',
            'navigation_command_gate = fastlio_terrain_navigation.navigation_command_gate:main',
            'simulation_command_gate = fastlio_terrain_navigation.simulation_command_gate:main',
            'probe_mapping_state_machine = fastlio_terrain_navigation.probe_mapping_state_machine:main',
        ],
    },
)
