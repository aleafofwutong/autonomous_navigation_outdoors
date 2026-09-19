#!/usr/bin/env python3
"""Read-only real-camera ribbon and front-cloud obstacle preflight."""

import argparse
import math
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool
import yaml

from m1_ribbon_geometry import detect_ribbon_pair, front_cloud_clearance, ribbon_command
from m1_scan_geometry import scan_clearance


def sensor_stamp_age(message):
    stamp = message.header.stamp
    return time.time() - stamp.sec - stamp.nanosec * 1e-9


class RibbonPreflight(Node):
    def __init__(self, lidar_to_base, debug=False):
        super().__init__('m1_ribbon_readonly')
        self.transform = lidar_to_base
        self.debug = debug
        self.seen = {}
        self.values = {}
        self.command = None
        self.cloud_clearance = None
        self.scan_clearance = None
        self.frame_index = 0
        self.clock_offset = None
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic, name, qos in (
            ('/switch_controller/hw_estop/state', 'estop', qos_profile_sensor_data),
            ('/imu_shm_publisher/fall_state', 'fall', latched),
            ('/meb_brake', 'brake', qos_profile_sensor_data),
        ):
            self.create_subscription(Bool, topic,
                                     lambda m, key=name: self._record(key, m.data), qos)
        self.create_subscription(CompressedImage, '/front_camera/image_compressed',
                                 self.on_image, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/front_lidar', self.on_cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/laser_scan', self.on_scan,
                                 qos_profile_sensor_data)

    def _record(self, key, value):
        self.values[key] = value
        self.seen[key] = time.monotonic()

    def _stamp_ok(self, key, message):
        age = sensor_stamp_age(message)
        self._record(key + '_stamp_age', round(age, 3))
        if self.clock_offset is None:
            self.clock_offset = age
        return -0.15 <= age - self.clock_offset <= 0.5

    def on_image(self, message):
        if not self._stamp_ok('image', message):
            self.command = (0.0, 0.0, 'image_stamp_stale')
            return
        image = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
        if image is None or image.shape[1] < 640:
            self.command = (0.0, 0.0, 'image_invalid')
            return
        observation = detect_ribbon_pair(image)
        self.command = ribbon_command(observation)
        self.frame_index += 1
        if self.debug and self.frame_index in (1, 10, 20):
            cv2.imwrite('/tmp/m1_ribbon_frame_%02d.jpg' % self.frame_index, image)
        self.seen['image'] = time.monotonic()

    def on_cloud(self, message):
        if message.header.frame_id != 'rslidar_head' or not self._stamp_ok('cloud', message):
            self.cloud_clearance = None
            return
        raw = point_cloud2.read_points(message, field_names=('x', 'y', 'z'), skip_nans=True)
        points = np.column_stack((raw['x'], raw['y'], raw['z']))
        self.cloud_clearance = front_cloud_clearance(points, self.transform)
        if self.debug and not self.values.get('cloud_near_points'):
            self.values['raw_cloud_clearance'] = front_cloud_clearance(points, np.eye(4))
            base = points @ self.transform[:3, :3].T + self.transform[:3, 3]
            candidates = base[(base[:, 0] >= 0.55) & (base[:, 2] >= 0.12)
                              & (base[:, 2] <= 1.30) & (np.abs(base[:, 1]) <= 0.41)]
            self.values['cloud_near_points'] = np.round(
                candidates[np.argsort(candidates[:, 0])[:8]], 3).tolist()
            self.values['cloud_points_total'] = len(points)
            self.values['z_by_forward_bin'] = {
                str(lower): np.round(np.percentile(base[
                    (base[:, 0] >= lower) & (base[:, 0] < lower + 0.5)
                    & (np.abs(base[:, 1]) <= 0.41), 2], (10, 50, 90)), 3).tolist()
                for lower in (0.5, 1.0, 2.0, 3.0)
                if np.any((base[:, 0] >= lower) & (base[:, 0] < lower + 0.5)
                          & (np.abs(base[:, 1]) <= 0.41))
            }
            self.values['cloud_min_by_x'] = {
                str(cutoff): round(float(np.min(candidates[
                    candidates[:, 0] >= cutoff, 0])), 2)
                if np.any(candidates[:, 0] >= cutoff) else None
                for cutoff in (0.75, 1.0, 1.5, 2.0)
            }
        self.seen['cloud'] = time.monotonic()

    def on_scan(self, message):
        if not self._stamp_ok('scan', message):
            self.scan_clearance = None
            return
        self.scan_clearance = scan_clearance(message)
        self.seen['scan'] = time.monotonic()

    def status(self):
        now = time.monotonic()
        ages = {k: round(now - self.seen[k], 2) for k in self.seen}
        reason = 'ready'
        if self.values.get('estop') is not False or self.values.get('fall') is not False or self.values.get('brake') is True:
            reason = 'estop_fall_or_brake'
        elif any(now - self.seen.get(k, -math.inf) > limit for k, limit in
                 (('estop', 1.0), ('image', 0.5), ('cloud', 0.5), ('scan', 0.5))):
            reason = 'sensor_missing_or_stale'
        elif any(abs(self.values[k + '_stamp_age'] - self.clock_offset) > 0.5
                 for k in ('image', 'cloud', 'scan')):
            reason = 'sensor_clock_offset_changed'
        elif self.command is None or self.command[0] <= 0.0:
            reason = self.command[2] if self.command else 'no_ribbon_command'
        elif self.cloud_clearance is None or self.scan_clearance is None:
            reason = 'lidar_invalid'
        elif (math.isfinite(self.cloud_clearance) and math.isfinite(self.scan_clearance)
              and abs(self.cloud_clearance - self.scan_clearance) > 0.8):
            reason = 'cloud_scan_geometry_mismatch'
        elif min(self.cloud_clearance, self.scan_clearance) <= 2.1:
            reason = 'obstacle_within_2m_standoff'
        return reason, ages


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--transform', type=Path,
                        default=Path(__file__).with_name('m1_front_lidar_transform.yaml'))
    parser.add_argument('--seconds', type=float, default=8.0)
    parser.add_argument('--debug', action='store_true')
    args = parser.parse_args()
    calibration = yaml.safe_load(args.transform.read_text())
    transform = np.asarray(calibration['imu_front_to_base']) @ np.asarray(
        calibration['lidar_front_to_imu_front'])
    rclpy.init()
    node = RibbonPreflight(transform, debug=args.debug)
    try:
        deadline = time.monotonic() + min(max(args.seconds, 1.0), 20.0)
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.frame_index and node.frame_index % 5 == 0:
                reason, ages = node.status()
                print('frames=%d vision=%s cloud=%s scan=%s state=%s ages=%s' % (
                    node.frame_index, node.command, node.cloud_clearance,
                    node.scan_clearance, reason, ages), flush=True)
                node.frame_index += 1
        reason, ages = node.status()
        print('FINAL reason=%s vision=%s cloud=%s scan=%s states=%s ages=%s' % (
            reason, node.command, node.cloud_clearance, node.scan_clearance,
            node.values, ages), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
