"""Geometry checks for the short supervised M1 velocity probe."""

import math
from types import SimpleNamespace
import unittest

from m1_scan_geometry import scan_clearance


def scan():
    return SimpleNamespace(
        header=SimpleNamespace(frame_id='base_link'),
        range_min=0.05,
        range_max=15.0,
        angle_min=-math.pi,
        angle_increment=math.pi / 180,
        ranges=[math.inf] * 361,
    )


class ScanClearanceTests(unittest.TestCase):
    def test_side_walls_and_measured_self_returns_are_not_forward_obstacles(self):
        sample = scan()
        sample.ranges[186] = 0.47
        sample.ranges[187] = 0.46
        sample.ranges[227] = 1.04
        sample.ranges[133] = 1.04
        sample.ranges[178] = 5.20
        self.assertGreater(scan_clearance(sample), 2.1)

    def test_real_obstacle_in_body_path_triggers_two_meter_stop(self):
        sample = scan()
        sample.ranges[180] = 2.40
        self.assertLess(scan_clearance(sample), 2.1)

    def test_near_forward_return_outside_self_mask_is_not_ignored(self):
        sample = scan()
        sample.ranges[180] = 0.62
        self.assertLess(scan_clearance(sample), 2.1)


if __name__ == '__main__':
    unittest.main()
