"""Image-support and 3D obstacle checks for the bounded ribbon pilot."""

import math
from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] /
                       'src/fastlio_terrain_navigation/fastlio_terrain_navigation'))
from red_boundary_core import BoundaryLine, LaneObservation, detect_red_boundaries
from m1_ribbon_geometry import detect_ribbon_pair, front_cloud_clearance, ribbon_command


class RibbonPilotTests(unittest.TestCase):
    def test_live_snapshot_uses_only_shared_edge_support(self):
        image = cv2.imread('/tmp/front_ribbon_snapshot.jpg')
        if image is None:
            self.skipTest('onsite camera snapshot unavailable')
        observation = detect_ribbon_pair(image)
        speed, yaw, reason = ribbon_command(observation)
        self.assertEqual(reason, 'tracking_ribbons')
        self.assertEqual(speed, 0.10)
        self.assertTrue(0.0 < yaw <= 0.03)

    def test_real_compressed_frames_keep_both_ribbons(self):
        for index in (1, 10, 20):
            image = cv2.imread('/tmp/m1_ribbon_frame_%02d.jpg' % index)
            if image is None:
                self.skipTest('onsite compressed-image samples unavailable')
            with self.subTest(index=index):
                self.assertEqual(ribbon_command(detect_ribbon_pair(image))[2],
                                 'tracking_ribbons')

    def test_disjoint_edges_stop(self):
        left = BoundaryLine(0, 200, 100, 200, 500)
        right = BoundaryLine(0, 1700, 300, 400, 500)
        obs = LaneObservation(left, right, 1920, 1080, 0, 0, 0, 0,
                              0, 0, 0.5, 0.9)
        self.assertEqual(ribbon_command(obs)[0], 0.0)

    def test_front_cloud_ignores_floor_and_side_and_stops_at_two_metres(self):
        points = np.tile([3.0, 2.0, 0.5], (101, 1)).astype(np.float32)
        points[0] = [2.4, 0.0, 0.5]
        points[1] = [1.0, 0.0, 0.0]
        self.assertAlmostEqual(front_cloud_clearance(points, np.eye(4)), 1.95, 3)
        points[0] = [2.4, 2.0, 0.5]
        self.assertTrue(math.isinf(front_cloud_clearance(points, np.eye(4))))
        points[0] = [0.65, 0.0, 0.5]
        self.assertAlmostEqual(front_cloud_clearance(points, np.eye(4)), 0.20, 3)


if __name__ == '__main__':
    unittest.main()
