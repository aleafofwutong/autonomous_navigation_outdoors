"""Observe real red ribbons and publish a fail-closed preview path."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')
    params = package_share + '/config/red_boundary_follower.yaml'
    return LaunchDescription([
        Node(
            package='fastlio_terrain_navigation',
            executable='red_boundary_follower',
            name='red_boundary_follower',
            output='screen',
            parameters=[
                params,
                {
                    'image_topic': '/front_camera/image',
                    'camera_info_topic': '/front_camera/camera_info',
                    'output_cmd_vel_topic': (
                        '/navigation/ribbon_preview/cmd_vel'
                    ),
                    'terrain_costmap_topic': '/terrain_map/costmap',
                    'odometry_topic': '/odom/current_pose',
                    'command_mode': 'follow',
                    'motion_enabled': False,
                    'use_terrain_guard': True,
                    'use_lidar_guard': True,
                    'required_lidar_sensors': ['front'],
                    'front_lidar_topic': '/front_lidar',
                    'max_forward_speed': 0.10,
                    'obstacle_standoff_distance': 2.0,
                    'require_estop_heartbeat': True,
                    # The M1 currently publishes no CameraInfo. Fallback
                    # projection is diagnostic only and remains invalid for
                    # costmap fusion or motion until calibration is verified.
                    'require_camera_info': False,
                    'camera_pose_verified': False,
                    'publish_metric_boundaries': True,
                    'processing_width': 640,
                    'opencv_threads': 1,
                    'semantic_ribbon_width': 0.04,
                    'horizontal_fov_deg': 90.0,
                    'camera_x': 0.30,
                    'camera_y': 0.0,
                    'camera_height': 0.65,
                    'camera_roll_deg': 0.0,
                    'camera_pitch_down_deg': 0.0,
                    'camera_yaw_deg': 0.0,
                    'ribbon_height': 0.80,
                    'base_frame': 'base_link',
                },
            ],
        ),
        Node(
            package='fastlio_terrain_navigation',
            executable='ribbon_costmap_fuser',
            name='ribbon_costmap_fuser',
            output='screen',
            parameters=[{
                'terrain_costmap_topic': '/terrain_map/costmap',
                'boundary_cloud_topic': '/red_boundary/boundary_cloud',
                'perception_valid_topic': '/red_boundary/boundary_valid',
                'odometry_topic': '/odom/current_pose',
                'output_costmap_topic': '/terrain_map/ribbon_costmap',
                'map_frame': 'odom',
                'base_frame': 'base_link',
                'observation_ttl_s': 0.0,
                'clear_on_invalid': False,
                'minimum_observation_period_s': 0.50,
                'maximum_observations': 500,
                'boundary_thickness_m': 0.12,
            }],
        ),
    ])
