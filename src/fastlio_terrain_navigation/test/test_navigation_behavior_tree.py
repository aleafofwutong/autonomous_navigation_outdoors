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


def test_nav_to_pose_keeps_valid_path_between_periodic_replans():
    root = ET.parse(NAV_TO_POSE_TREE).getroot()

    assert len(root.findall('.//PlannerSelector')) == 1
    assert len(root.findall('.//ControllerSelector')) == 1
    assert len(root.findall('.//GlobalUpdatedGoal')) == 1
    assert len(root.findall('.//IsPathValid')) == 1

    timers = root.findall('.//PathExpiringTimer')
    assert len(timers) == 1
    assert float(timers[0].attrib['seconds']) >= 10.0

    planners = root.findall('.//ComputePathToPose')
    assert len(planners) == 1
    assert planners[0].attrib['planner_id'] == '{selected_planner}'

    followers = root.findall('.//FollowPath')
    assert len(followers) == 2
    assert followers[0].attrib['controller_id'] == '{selected_controller}'
    assert followers[1].attrib['controller_id'] == 'DWB'


def test_nav_to_pose_condition_plugins_are_loaded():
    parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))
    plugin_names = parameters['bt_navigator']['ros__parameters'][
        'plugin_lib_names'
    ]

    assert 'nav2_globally_updated_goal_condition_bt_node' in plugin_names
    assert 'nav2_is_path_valid_condition_bt_node' in plugin_names
    assert 'nav2_path_expiring_timer_condition' in plugin_names


def test_turning_counts_as_navigation_progress():
    parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))
    controller = parameters['controller_server']['ros__parameters']
    checker = controller['progress_checker']
    goal_checker = controller['goal_checker']

    assert checker['plugin'] == 'nav2_controller::PoseProgressChecker'
    assert 0.0 < checker['required_movement_angle'] <= 0.20
    assert 8.0 <= checker['movement_time_allowance'] <= 12.0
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
    assert mppi['wz_std'] >= 0.5
    assert mppi['PathFollowCritic']['cost_weight'] > mppi['PathAlignCritic']['cost_weight']
    assert 'DWB' in controller['controller_plugins']


def test_local_costmap_does_not_retain_duplicate_terrain_obstacles():
    parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))
    local_costmap = parameters['local_costmap']['local_costmap']['ros__parameters']

    assert local_costmap['plugins'] == ['terrain_layer', 'inflation_layer']
    assert 'obstacle_layer' not in local_costmap
