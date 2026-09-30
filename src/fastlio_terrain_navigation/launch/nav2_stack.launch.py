"""Start the Nav2 servers with terrain-specific planner/controller plugins."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    package_share = get_package_share_directory('fastlio_terrain_navigation')
    default_params = package_share + '/config/nav2_params.yaml'
    to_pose_tree = (
        package_share
        + '/behavior_trees/navigate_to_pose_with_terrain_selectors.xml'
    )
    through_poses_tree = (
        package_share
        + '/behavior_trees/navigate_through_poses_with_terrain_selectors.xml'
    )
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    namespace = LaunchConfiguration('namespace')
    output_cmd_vel_topic = LaunchConfiguration('output_cmd_vel_topic')
    costmap_topic = LaunchConfiguration('costmap_topic')
    max_linear_speed = LaunchConfiguration('max_linear_speed')
    min_linear_speed = LaunchConfiguration('min_linear_speed')
    linear_velocity_std = LaunchConfiguration('linear_velocity_std')
    max_angular_speed = LaunchConfiguration('max_angular_speed')
    min_angular_speed = LaunchConfiguration('min_angular_speed')
    configured_params = RewrittenYaml(
        source_file=params_file,
        root_key=namespace,
        param_rewrites={},
        convert_types=True,
    )
    common_parameters = [
        configured_params,
        {'use_sim_time': use_sim_time},
    ]
    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
    ]
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument(
            'output_cmd_vel_topic', default_value='/cmd_vel'
        ),
        DeclareLaunchArgument(
            'costmap_topic', default_value='/terrain_map/costmap'
        ),
        DeclareLaunchArgument('max_linear_speed', default_value='0.16'),
        DeclareLaunchArgument('min_linear_speed', default_value='-0.08'),
        DeclareLaunchArgument('linear_velocity_std', default_value='0.08'),
        DeclareLaunchArgument('max_angular_speed', default_value='0.42'),
        DeclareLaunchArgument('min_angular_speed', default_value='-0.42'),
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            namespace=namespace,
            output='screen',
            parameters=common_parameters + [{
                'FollowPath.vx_max': ParameterValue(
                    max_linear_speed, value_type=float
                ),
                'FollowPath.vx_min': ParameterValue(
                    min_linear_speed, value_type=float
                ),
                'FollowPath.vx_std': ParameterValue(
                    linear_velocity_std, value_type=float
                ),
                'FollowPath.wz_max': ParameterValue(
                    max_angular_speed, value_type=float
                ),
                'DWB.max_vel_x': ParameterValue(
                    max_linear_speed, value_type=float
                ),
                'DWB.min_vel_x': ParameterValue(
                    min_linear_speed, value_type=float
                ),
                'DWB.max_speed_xy': ParameterValue(
                    max_linear_speed, value_type=float
                ),
                'DWB.max_vel_theta': ParameterValue(
                    max_angular_speed, value_type=float
                ),
            }],
            remappings=[
                ('cmd_vel', 'cmd_vel_nav'),
                ('/terrain_map/costmap', costmap_topic),
            ],
        ),
        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            namespace=namespace,
            output='screen',
            parameters=common_parameters,
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            namespace=namespace,
            output='screen',
            parameters=common_parameters,
            remappings=[('/terrain_map/costmap', costmap_topic)],
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            namespace=namespace,
            output='screen',
            parameters=common_parameters,
            remappings=[('cmd_vel', output_cmd_vel_topic)],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            namespace=namespace,
            output='screen',
            parameters=common_parameters + [{
                'default_nav_to_pose_bt_xml': to_pose_tree,
                'default_nav_through_poses_bt_xml': through_poses_tree,
            }],
        ),
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            namespace=namespace,
            output='screen',
            parameters=common_parameters,
        ),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            namespace=namespace,
            output='screen',
            parameters=common_parameters + [{
                'max_velocity': [
                    max_linear_speed, 0.0, max_angular_speed
                ],
                'min_velocity': [
                    min_linear_speed, 0.0, min_angular_speed
                ],
            }],
            remappings=[
                ('cmd_vel', 'cmd_vel_nav'),
                ('cmd_vel_smoothed', output_cmd_vel_topic),
            ],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            namespace=namespace,
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': lifecycle_nodes,
            }],
        ),
    ])
