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
    assert len(followers) == 1
    assert followers[0].attrib['controller_id'] == '{selected_controller}'


def test_nav_to_pose_condition_plugins_are_loaded():
    parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))
    plugin_names = parameters['bt_navigator']['ros__parameters'][
        'plugin_lib_names'
    ]

    assert 'nav2_globally_updated_goal_condition_bt_node' in plugin_names
    assert 'nav2_is_path_valid_condition_bt_node' in plugin_names
    assert 'nav2_path_expiring_timer_condition' in plugin_names
