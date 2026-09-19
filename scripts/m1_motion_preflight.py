#!/usr/bin/env python3
"""Read-only M1 motion preflight; never publishes a velocity command."""

import argparse
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import Bool, String


class MotionPreflight(Node):
    def __init__(self):
        super().__init__('m1_motion_preflight')
        self.last = {}
        self.state = {}
        subscriptions = (
            (Bool, '/switch_controller/hw_estop/state', 'estop', lambda m: m.data),
            (Bool, '/imu_shm_publisher/fall_state', 'fall', lambda m: m.data),
            (Bool, '/meb_brake', 'brake', lambda m: m.data),
            (String, '/remote/status', 'mode', lambda m: m.data),
            (Odometry, '/odom/current_pose', 'odom', lambda m: m.pose.pose.position.x),
            (PointCloud2, '/front_lidar', 'front_lidar', lambda m: m.width * m.height),
            (Image, '/front_camera/image', 'front_camera', lambda m: (m.width, m.height)),
        )
        for message_type, topic, key, extract in subscriptions:
            self.create_subscription(
                message_type, topic,
                lambda message, k=key, fn=extract: self.record(k, fn(message)),
                qos_profile_sensor_data,
            )

    def record(self, key, value):
        self.state[key] = value
        self.last[key] = time.monotonic()

    def report(self):
        now = time.monotonic()
        for key in ('estop', 'fall', 'brake', 'mode', 'odom',
                    'front_lidar', 'front_camera'):
            age = now - self.last[key] if key in self.last else None
            print('%s=%r age=%s' % (
                key, self.state.get(key),
                'missing' if age is None else '%.2fs' % age,
            ))
        for topic in ('/remote/cmd_vel', '/handle_vel', '/cmd_vel',
                      '/robot_control_server/mc_cmd'):
            publishers = self.get_publishers_info_by_topic(topic)
            subscribers = self.get_subscriptions_info_by_topic(topic)
            print('%s publishers=%s subscribers=%s' % (
                topic,
                [p.node_name for p in publishers],
                [s.node_name for s in subscribers],
            ))
        print('NO MOTION: this check does not validate the motor command '
              'path, a 2 m obstacle stop, or the physical E-stop.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--observe-seconds', type=float, default=5.0)
    options = parser.parse_args()
    if not 0 < options.observe_seconds <= 30:
        parser.error('--observe-seconds must be in (0, 30]')

    rclpy.init()
    node = MotionPreflight()
    try:
        deadline = time.monotonic() + options.observe_seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.report()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
