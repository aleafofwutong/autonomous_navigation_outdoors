#!/usr/bin/env python3
"""Onsite-only straight 0.1 m/s pulse, guarded by the M1 front laser."""

import argparse
import math
import signal
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from m1_scan_geometry import (
    REACTION_ALLOWANCE, STANDOFF_DISTANCE, scan_clearance,
)


SPEED_MPS = 0.1
PULSE_SECONDS = 5.0
ZERO_SECONDS = 3.0


class MotionProbe(Node):
    def __init__(self):
        super().__init__('m1_bounded_motion_probe')
        self.values = {}
        self.seen = {}
        self.clearance = None
        self.position = None
        self.velocity = None
        self.pub = self.create_publisher(
            Twist, '/remote/cmd_vel',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        for message_type, topic, key, qos in (
            (Bool, '/switch_controller/hw_estop/state', 'estop', qos_profile_sensor_data),
            (Bool, '/imu_shm_publisher/fall_state', 'fall', latched),
            (Bool, '/meb_brake', 'brake', qos_profile_sensor_data),
            (String, '/remote/status', 'mode', qos_profile_sensor_data),
        ):
            self.create_subscription(
                message_type, topic,
                lambda msg, name=key: self.record(name, msg.data),
                qos,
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
        pos = odom.pose.pose.position
        twist = odom.twist.twist
        self.position = (pos.x, pos.y)
        self.velocity = (math.hypot(twist.linear.x, twist.linear.y),
                         twist.angular.z)
        self.seen['odom'] = time.monotonic()

    def ready(self):
        now = time.monotonic()
        ages = {'estop': 1.0, 'mode': 5.0,
                'odom': 0.4, 'scan': 0.4}
        return (self.pub.get_subscription_count() == 1
                and all(now - self.seen.get(key, -math.inf) < age
                        for key, age in ages.items())
                and self.values.get('estop') is False
                and self.values.get('fall') is False
                and self.values.get('brake') is not True
                and self.values.get('mode') == 'walk'
                and self.clearance is not None
                and self.clearance > STANDOFF_DISTANCE + REACTION_ALLOWANCE
                and self.position is not None)

    def send(self, speed):
        msg = Twist()
        msg.linear.x = speed
        self.pub.publish(msg)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--armed', action='store_true')
    if not parser.parse_args().armed:
        parser.error('motion requires --armed and onsite physical E-stop')

    rclpy.init()
    node = MotionProbe()
    origin = None
    try:
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and not node.ready():
            rclpy.spin_once(node, timeout_sec=0.05)
        if not node.ready():
            raise RuntimeError('preflight refused: subscriber=%d, states=%s, '
                               'laser_clearance=%s, last=%s' % (
                                   node.pub.get_subscription_count(),
                                   node.values, node.clearance, node.seen))
        origin = node.position
        print('START %.2f m/s for at most %.1f s; laser=%.2f m' % (
            SPEED_MPS, PULSE_SECONDS, node.clearance), flush=True)
        deadline = time.monotonic() + PULSE_SECONDS
        while time.monotonic() < deadline:
            if not node.ready():
                raise RuntimeError('lost safety state or laser below 2 m')
            if (math.dist(origin, node.position) > 0.75
                    or (node.velocity is not None
                        and (node.velocity[0] > 0.25
                             or abs(node.velocity[1]) > 0.25))):
                raise RuntimeError('unexpected robot motion')
            node.send(SPEED_MPS)
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        print('STOP: publishing zero for %.1f s' % ZERO_SECONDS, flush=True)
        deadline = time.monotonic() + ZERO_SECONDS
        while time.monotonic() < deadline and rclpy.ok():
            node.send(0.0)
            rclpy.spin_once(node, timeout_sec=0.05)
        print('FINAL position=%s displacement=%s velocity=%s' % (
            node.position,
            math.dist(origin, node.position)
            if origin is not None and node.position is not None else 'unknown',
            node.velocity), flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    signal.signal(signal.SIGHUP, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    main()
