from pathlib import Path
import math
import xml.etree.ElementTree as ET

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
NAV2_PARAMS = PACKAGE_ROOT / 'config' / 'nav2_params.yaml'
EXPLORER_PARAMS = PACKAGE_ROOT / 'config' / 'terrain_explorer.yaml'
NAV_TO_POSE_TREE = (
    PACKAGE_ROOT
    / 'behavior_trees'
    / 'navigate_to_pose_with_terrain_selectors.xml'
)
NAV_THROUGH_POSES_TREE = (
    PACKAGE_ROOT
    / 'behavior_trees'
    / 'navigate_through_poses_with_terrain_selectors.xml'
)


def test_nav_to_pose_plans_immediately_and_keeps_failed_replans_isolated():
    root = ET.parse(NAV_TO_POSE_TREE).getroot()

    assert len(root.findall('.//PlannerSelector')) == 1
    assert len(root.findall('.//ControllerSelector')) == 1
    assert len(root.findall('.//GoalUpdatedController')) == 1
    assert len(root.findall('.//IsPathValid')) == 0

    timers = root.findall('.//PathExpiringTimer')
    assert len(timers) == 1
    assert float(timers[0].attrib['seconds']) >= 30.0

    planners = root.findall('.//ComputePathToPose')
    assert len(planners) == 2
    for planner in planners:
        assert planner.attrib['planner_id'] == '{selected_planner}'
        assert planner.attrib['path'] == '{candidate_path}'

    promoters = root.findall('.//SetBlackboard')
    assert len(promoters) == 2
    for promoter in promoters:
        assert promoter.attrib['value'] == '{candidate_path}'
        assert promoter.attrib['output_key'] == 'path'

    followers = root.findall('.//FollowPath')
    assert len(followers) == 1
    assert followers[0].attrib['controller_id'] == '{selected_controller}'
    assert root.find('.//Fallback[@name="FallbackToDwbOnControllerFailure"]') is None

    controller_recovery = root.find(
        './/RecoveryNode[@name="FollowTerrainPath"]'
    )
    assert controller_recovery is not None
    assert controller_recovery.attrib['number_of_retries'] == '1'
    assert root.find(
        './/RecoveryNode[@name="RetrySelectedControllerAfterLocalClear"]'
    ) is None

    navigation_recovery = root.find(
        './/RecoveryNode[@name="TerrainNavigation"]'
    )
    assert navigation_recovery.attrib['number_of_retries'] == '1'
    assert not root.findall('.//Spin')
    assert not root.findall('.//BackUp')


def test_failed_waypoint_replan_cannot_clear_active_path():
    root = ET.parse(NAV_THROUGH_POSES_TREE).getroot()

    planners = root.findall('.//ComputePathThroughPoses')
    promoters = root.findall('.//SetBlackboard')
    assert len(planners) == 1
    assert len(promoters) == 1
    assert planners[0].attrib['path'] == '{candidate_path}'
    assert promoters[0].attrib['value'] == '{candidate_path}'
    assert promoters[0].attrib['output_key'] == 'path'


def test_nav_to_pose_condition_plugins_are_loaded():
    parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))
    plugin_names = parameters['bt_navigator']['ros__parameters'][
        'plugin_lib_names'
    ]

    assert 'nav2_goal_updated_controller_bt_node' in plugin_names
    assert 'nav2_is_path_valid_condition_bt_node' not in plugin_names
    assert 'nav2_path_expiring_timer_condition' in plugin_names


def test_real_frontier_prefilter_does_not_duplicate_nav2_footprint_margin():
    parameters = yaml.safe_load(
        EXPLORER_PARAMS.read_text(encoding='utf-8')
    )['terrain_explorer']['ros__parameters']

    assert parameters['frontier_clearance_m'] >= 1.20
    assert parameters['obstacle_clearance_m'] >= 0.55
    assert parameters['path_clearance_m'] >= 0.55
    assert parameters['centerline_weight'] > 0.0
    assert parameters['route_exclusion_radius_m'] > 0.0
    assert parameters['goal_unsafe_confirmations'] >= 5
    assert parameters['completion_confirmations'] >= 8
    assert parameters['completion_map_stability_cells'] >= 25


def test_turning_counts_as_navigation_progress():
    parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))
    controller = parameters['controller_server']['ros__parameters']
    checker = controller['progress_checker']
    goal_checker = controller['goal_checker']

    assert checker['plugin'] == 'nav2_controller::PoseProgressChecker'
    assert 0.0 < checker['required_movement_angle'] <= 0.20
    assert 15.0 <= checker['movement_time_allowance'] <= 25.0
    assert goal_checker['yaw_goal_tolerance'] <= 0.20


def test_global_planners_preserve_requested_goal_orientation():
    parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))
    planner = parameters['planner_server']['ros__parameters']

    for plugin_name in ('Smac2D', 'NavFn', 'ThetaStar'):
        assert planner[plugin_name]['use_final_approach_orientation'] is False


def test_surface_3d_is_default_and_uses_all_terrain_layers():
    parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))
    planner = parameters['planner_server']['ros__parameters']
    surface = planner['Surface3D']

    assert planner['planner_plugins'][0] == 'Surface3D'
    assert surface['plugin'] == (
        'fastlio_terrain_navigation_cpp/SurfaceAStarPlanner'
    )
    assert surface['max_slope_deg'] == 35.0
    assert surface['max_step_height'] == 0.35
    assert surface['require_terrain_layers'] is True
    assert surface['minimum_clearance'] >= 0.55
    assert surface['preferred_clearance'] >= 1.20
    assert surface['clearance_weight'] > 0.0
    for topic in ('elevation_topic', 'slope_topic', 'roughness_topic', 'step_topic'):
        assert surface[topic].startswith('/terrain_map/')

    for tree in (NAV_TO_POSE_TREE, NAV_THROUGH_POSES_TREE):
        root = ET.parse(tree).getroot()
        selector = root.find('.//PlannerSelector')
        assert selector.attrib['default_planner'] == 'Surface3D'


def test_mppi_has_turn_horizon_and_dwb_remains_manually_selectable():
    parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))
    controller = parameters['controller_server']['ros__parameters']
    mppi = controller['FollowPath']

    assert mppi['time_steps'] * mppi['model_dt'] >= 3.0
    assert math.isclose(
        mppi['model_dt'], 1.0 / controller['controller_frequency']
    )
    # The real Orin must retain CPU headroom for its 10 Hz lidar and terrain
    # health pipelines while MPPI is active.
    assert 400 <= mppi['batch_size'] <= 800
    assert mppi['visualize'] is False
    assert mppi['iteration_count'] == 1
    assert 0.05 <= mppi['vx_std'] <= 0.10
    assert 0.20 <= mppi['wz_std'] <= 0.30
    assert mppi['regenerate_noises'] is True
    assert mppi['vx_max'] <= 0.17
    assert mppi['wz_max'] <= 0.43
    assert mppi['PathFollowCritic']['cost_weight'] > mppi['PathAlignCritic']['cost_weight']
    assert (
        mppi['GoalAngleCritic']['threshold_to_consider']
        <= controller['goal_checker']['xy_goal_tolerance']
    )
    assert 'VelocityDeadbandCritic' in mppi['critics']
    assert (
        mppi['VelocityDeadbandCritic']['deadband_velocities'][0]
        > parameters['velocity_smoother']['ros__parameters'][
            'deadband_velocity'
        ][0]
    )
    assert 'DWB' in controller['controller_plugins']
    assert controller['DWB']['vtheta_samples'] % 2 == 1
    assert controller['controller_frequency'] == 10.0
    smoother = parameters['velocity_smoother']['ros__parameters']
    assert smoother['max_velocity'][0] == mppi['vx_max']
    assert smoother['max_velocity'][2] == mppi['wz_max']


def test_local_costmap_pairs_high_rate_marking_with_explicit_clearing():
    parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))
    local_costmap = parameters['local_costmap']['local_costmap']['ros__parameters']

    assert local_costmap['plugins'] == [
        'terrain_layer', 'local_obstacle_layer', 'inflation_layer'
    ]
    obstacle_layer = local_costmap['local_obstacle_layer']
    assert obstacle_layer['observation_sources'] == (
        'local_marking local_clearing'
    )
    assert obstacle_layer['local_marking']['marking'] is True
    assert obstacle_layer['local_marking']['clearing'] is False
    assert obstacle_layer['local_clearing']['marking'] is False
    assert obstacle_layer['local_clearing']['clearing'] is True
    assert obstacle_layer['local_marking']['observation_persistence'] == 0.0
    assert obstacle_layer['local_clearing']['observation_persistence'] == 0.0
