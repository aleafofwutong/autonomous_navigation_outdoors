from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
NAV2_PARAMS = PACKAGE_ROOT / 'config' / 'nav2_params.yaml'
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
    assert len(followers) == 2
    assert followers[0].attrib['controller_id'] == '{selected_controller}'
    assert followers[1].attrib['controller_id'] == 'DWB'

    retry = root.find(
        './/RecoveryNode[@name="RetrySelectedControllerAfterLocalClear"]'
    )
    assert retry is not None
    assert retry.attrib['number_of_retries'] == '1'
    assert retry.find('./FollowPath') is followers[0]
    assert retry.find('./ClearEntireCostmap') is not None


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


def test_mppi_has_turn_horizon_and_dwb_fallback():
    parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))
    controller = parameters['controller_server']['ros__parameters']
    mppi = controller['FollowPath']

    assert mppi['time_steps'] * mppi['model_dt'] >= 3.0
    assert 800 <= mppi['batch_size'] <= 1200
    assert mppi['visualize'] is False
    assert mppi['iteration_count'] == 1
    assert 0.15 <= mppi['vx_std'] <= 0.20
    assert 0.45 <= mppi['wz_std'] <= 0.55
    assert mppi['regenerate_noises'] is False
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


def test_local_costmap_does_not_retain_duplicate_terrain_obstacles():
    parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))
    local_costmap = parameters['local_costmap']['local_costmap']['ros__parameters']

    assert local_costmap['plugins'] == ['terrain_layer', 'inflation_layer']
    assert 'obstacle_layer' not in local_costmap
