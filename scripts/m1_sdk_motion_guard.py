#!/usr/bin/env python3
"""Supervise a bounded 0.1 m/s SDK pulse using ROS safety sensors."""

import argparse
import math
import os
import select
import signal
import subprocess
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from m1_scan_geometry import REACTION_ALLOWANCE, STANDOFF_DISTANCE, scan_clearance


class Guard(Node):
    def __init__(self):
        super().__init__('m1_sdk_motion_guard')
        self.values = {}
        self.seen = {}
        self.clearance = None
        self.position = None
        self.speed = None
        self.angular_speed = None
        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Bool, '/switch_controller/hw_estop/state',
            lambda msg: self.record('estop', msg.data), qos_profile_sensor_data,
        )
        self.create_subscription(
            Bool, '/imu_shm_publisher/fall_state',
            lambda msg: self.record('fall', msg.data), latched,
        )
        self.create_subscription(
            Bool, '/meb_brake',
            lambda msg: self.record('brake', msg.data), qos_profile_sensor_data,
        )
        self.create_subscription(
            LaserScan, '/laser_scan', self.on_scan, qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry, '/odom/current_pose', self.on_odom,
            qos_profile_sensor_data,
        )

    def record(self, key, value):
        self.values[key] = value
        self.seen[key] = time.monotonic()

    def on_scan(self, scan):
        self.clearance = scan_clearance(scan)
        self.seen['scan'] = time.monotonic()

    def on_odom(self, odom):
        pos, vel = odom.pose.pose.position, odom.twist.twist
        self.position = (pos.x, pos.y)
        self.speed = math.hypot(vel.linear.x, vel.linear.y)
        self.angular_speed = vel.angular.z
        self.seen['odom'] = time.monotonic()

    def ready(self):
        now = time.monotonic()
        return (self.values.get('estop') is False
                and self.values.get('fall') is False
                and self.values.get('brake') is not True
                and self.position is not None
                and self.clearance is not None
                and self.clearance > STANDOFF_DISTANCE + REACTION_ALLOWANCE
                and all(now - self.seen.get(key, -math.inf) < seconds
                        for key, seconds in (
                            ('estop', 1.0), ('scan', 0.4), ('odom', 0.4))))


def sdk_lines(child, pending):
    if not select.select([child.stdout], [], [], 0)[0]:
        return pending, []
    pending += os.read(child.stdout.fileno(), 4096)
    *lines, pending = pending.split(b'\n')
    return pending, [line.decode(errors='replace').strip() for line in lines]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--armed', action='store_true')
    parser.add_argument('--seconds', type=int, default=20)
    parser.add_argument('--sdk-binary', default='/tmp/m1_sdk_bounded_motion')
    args = parser.parse_args()
    if not args.armed:
        parser.error('onsite physical E-stop and --armed are required')
    if not 1 <= args.seconds <= 20:
        parser.error('--seconds must be in [1, 20]')

    rclpy.init()
    guard = Guard()
    child = None
    origin = None
    pending = b''
    try:
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and not guard.ready():
            rclpy.spin_once(guard, timeout_sec=0.05)
        if not guard.ready():
            raise RuntimeError('preflight refused: states=%s clearance=%s ages=%s' % (
                guard.values, guard.clearance,
                {k: round(time.monotonic() - v, 2) for k, v in guard.seen.items()}))
        print('PRECHECK clearance=%.2f m' % guard.clearance, flush=True)
        origin = guard.position
        child = subprocess.Popen(
            [args.sdk_binary, '192.168.168.168', '8082',
             '--seconds', str(args.seconds), '--armed'],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            bufsize=0,
        )
        deadline = time.monotonic() + args.seconds + 35.0
        next_report = time.monotonic()
        while child.poll() is None and time.monotonic() < deadline:
            rclpy.spin_once(guard, timeout_sec=0.05)
            if not guard.ready():
                raise RuntimeError('safety state or 2 m laser clearance lost')
            if (math.dist(origin, guard.position) > 0.5 + 0.1 * args.seconds
                    or guard.speed > 0.25
                    or abs(guard.angular_speed) > 0.25):
                raise RuntimeError('unexpected speed, turn or displacement')
            if time.monotonic() >= next_report:
                print('GUARD clearance=%.2f m odom_displacement=%.2f m' % (
                    guard.clearance, math.dist(origin, guard.position)), flush=True)
                next_report = time.monotonic() + 1.0
            pending, lines = sdk_lines(child, pending)
            for line in lines:
                if line:
                    print('SDK ' + line, flush=True)
        if child.poll() is None:
            raise RuntimeError('SDK motion exceeded time limit')
        if child.returncode:
            raise RuntimeError('SDK exited with status %d' % child.returncode)
    finally:
        if child is not None:
            if child.poll() is None:
                try:
                    child.stdin.write(b'STOP\n')
                    child.stdin.flush()
                except (BrokenPipeError, OSError):
                    pass
                child.send_signal(signal.SIGTERM)
            try:
                output, _ = child.communicate(timeout=8)
                remainder = pending + output
                if remainder.strip():
                    print('SDK ' + remainder.decode(errors='replace').strip(),
                          flush=True)
            except subprocess.TimeoutExpired:
                child.kill()
                child.communicate()
                print('SDK forced exit after stop timeout', flush=True)
        print('FINAL displacement=%s velocity=%s' % (
            math.dist(origin, guard.position)
            if origin is not None and guard.position is not None else 'unknown',
            guard.speed), flush=True)
        guard.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
