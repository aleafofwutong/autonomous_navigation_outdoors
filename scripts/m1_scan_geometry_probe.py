#!/usr/bin/env python3
"""Read-only LaserScan point locations relative to the M1 body."""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from m1_scan_geometry import scan_clearance


class ScanProbe(Node):
    def __init__(self):
        super().__init__('m1_scan_geometry_probe')
        self.scan = None
        self.frame_count = 0
        self.near_returns = []
        self.create_subscription(
            LaserScan, '/laser_scan', self.on_scan, qos_profile_sensor_data,
        )

    def on_scan(self, scan):
        self.scan = scan
        self.frame_count += 1
        near = [p for p in points(scan)
                if 0.35 < p[0] < 0.65 and abs(p[1]) < 0.41]
        self.near_returns.append(near)


def points(scan):
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
            continue
        angle = scan.angle_min + index * scan.angle_increment
        yield (distance * math.cos(angle), distance * math.sin(angle), angle)


def describe(label, sample):
    print('%s count=%d closest=%s' % (
        label, len(sample),
        [('%.2f' % x, '%.2f' % y, '%.0f' % math.degrees(a))
         for x, y, a in sorted(sample, key=lambda p: p[0])[:8]],
    ), flush=True)


def main():
    rclpy.init()
    node = ScanProbe()
    try:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        scan = node.scan
        if scan is None:
            raise RuntimeError('no laser scan received')
        xyz = list(points(scan))
        print('frame=%s points=%d range_max=%.1f' % (
            scan.header.frame_id, len(xyz), scan.range_max), flush=True)
        print('straight_body_clearance=%s m' % scan_clearance(scan), flush=True)
        print('scans=%d near_front_present=%d first=%s last=%s' % (
            node.frame_count,
            sum(bool(sample) for sample in node.near_returns),
            [(round(x, 3), round(y, 3))
             for x, y, _ in node.near_returns[0]]
            if node.near_returns else [],
            [(round(x, 3), round(y, 3))
             for x, y, _ in node.near_returns[-1]]
            if node.near_returns else [],
        ), flush=True)
        describe('old_wedge', [p for p in xyz if abs(p[2]) <= 0.45])
        describe('self_or_near_front', [p for p in xyz
                                        if 0 <= p[0] <= 0.45 and abs(p[1]) <= 0.41])
        describe('straight_body_corridor', [p for p in xyz
                                            if p[0] > 0.45 and abs(p[1]) <= 0.41])
        describe('side_walls', [p for p in xyz
                                if p[0] > 0.45 and 0.41 < abs(p[1]) < 1.0])
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
