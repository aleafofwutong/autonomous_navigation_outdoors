#!/usr/bin/env python3
"""Structural safety checks for the navigation behavior trees."""

from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import yaml


BEHAVIOR_TREE_DIRECTORY = Path(__file__).resolve().parents[1] / "behavior_trees"
NAV2_PARAMS = Path(__file__).resolve().parents[1] / "config" / "nav2" / "params.yaml"


class NavigationBehaviorTreesTest(unittest.TestCase):
    def _assert_smoothing_pipeline(self, filename, planner_tag):
        root = ET.parse(BEHAVIOR_TREE_DIRECTORY / filename).getroot()
        planners = root.findall(".//{}".format(planner_tag))
        smoothers = root.findall(".//SmoothPath")
        followers = root.findall(".//FollowPath")

        self.assertEqual(len(planners), 1)
        self.assertEqual(planners[0].attrib["path"], "{raw_path}")
        self.assertEqual(len(smoothers), 1)
        self.assertEqual(smoothers[0].attrib["unsmoothed_path"], "{raw_path}")
        self.assertEqual(smoothers[0].attrib["smoothed_path"], "{path}")
        self.assertEqual(smoothers[0].attrib["smoother_id"], "simple_smoother")
        self.assertEqual(smoothers[0].attrib["check_for_collisions"], "true")
        self.assertLessEqual(
            float(smoothers[0].attrib["max_smoothing_duration"]), 0.15
        )
        self.assertEqual(len(followers), 2)
        self.assertEqual(followers[0].attrib["path"], "{path}")
        self.assertEqual(followers[0].attrib["controller_id"], "{selected_controller}")
        self.assertEqual(followers[1].attrib["path"], "{path}")
        self.assertEqual(followers[1].attrib["controller_id"], "DWB")
        self.assertEqual(planners[0].attrib["planner_id"], "{selected_planner}")
        self.assertEqual(len(root.findall(".//PlannerSelector")), 1)
        self.assertEqual(len(root.findall(".//ControllerSelector")), 1)

    def test_navigate_to_pose_executes_smoothed_path(self):
        self._assert_smoothing_pipeline(
            "navigate_to_pose_with_smoothing.xml", "ComputePathToPose"
        )

    def test_navigate_through_poses_executes_smoothed_path(self):
        self._assert_smoothing_pipeline(
            "navigate_through_poses_with_smoothing.xml",
            "ComputePathThroughPoses",
        )

    def test_behavior_tree_paths_are_rewritable_launch_parameters(self):
        parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding="utf-8"))
        navigator_parameters = parameters["bt_navigator"]["ros__parameters"]

        self.assertIn("default_nav_to_pose_bt_xml", navigator_parameters)
        self.assertIn("default_nav_through_poses_bt_xml", navigator_parameters)

    def test_mppi_budget_and_clearance_are_bounded(self):
        parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding="utf-8"))
        controller = parameters["controller_server"]["ros__parameters"]
        mppi = controller["FollowPath"]

        prediction_horizon = mppi["time_steps"] * mppi["model_dt"]
        samples_per_cycle = (
            mppi["time_steps"]
            * mppi["batch_size"]
            * mppi["iteration_count"]
        )
        self.assertGreaterEqual(prediction_horizon, 2.2)
        self.assertLessEqual(samples_per_cycle, 40000)
        self.assertGreaterEqual(
            mppi["ObstaclesCritic.collision_margin_distance"], 0.10
        )
        self.assertLessEqual(
            controller["progress_checker"]["required_movement_radius"],
            controller["general_goal_checker"]["xy_goal_tolerance"],
        )
        self.assertGreaterEqual(
            controller["progress_checker"]["movement_time_allowance"], 8.0
        )
        self.assertLessEqual(
            controller["progress_checker"]["movement_time_allowance"], 12.0
        )
        self.assertEqual(
            controller["progress_checker"]["plugin"],
            "nav2_controller::PoseProgressChecker",
        )
        self.assertLessEqual(
            controller["progress_checker"]["required_movement_angle"], 0.20
        )

    def test_to_pose_keeps_valid_path_and_falls_back_to_dwb(self):
        for filename in (
            "navigate_to_pose_with_smoothing.xml",
            "navigate_to_pose_with_selectors.xml",
        ):
            root = ET.parse(BEHAVIOR_TREE_DIRECTORY / filename).getroot()
            self.assertEqual(len(root.findall(".//PathExpiringTimer")), 1)
            self.assertEqual(len(root.findall(".//IsPathValid")), 1)
            followers = root.findall(".//FollowPath")
            self.assertEqual(followers[0].attrib["controller_id"], "{selected_controller}")
            self.assertEqual(followers[1].attrib["controller_id"], "DWB")

    def test_all_configured_plugins_have_bt_selectable_ids(self):
        parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding="utf-8"))
        controller = parameters["controller_server"]["ros__parameters"]
        planner = parameters["planner_server"]["ros__parameters"]
        self.assertEqual(controller["controller_plugins"], ["FollowPath", "RPP", "DWB"])
        self.assertEqual(planner["planner_plugins"], ["GridBased", "ThetaStar", "Smac2D"])
        for filename in (
            "navigate_to_pose_with_smoothing.xml",
            "navigate_to_pose_with_selectors.xml",
            "navigate_through_poses_with_smoothing.xml",
            "navigate_through_poses_with_selectors.xml",
        ):
            root = ET.parse(BEHAVIOR_TREE_DIRECTORY / filename).getroot()
            self.assertEqual(len(root.findall(".//PlannerSelector")), 1)
            self.assertEqual(len(root.findall(".//ControllerSelector")), 1)


if __name__ == "__main__":
    unittest.main()
