#!/usr/bin/env python3
"""Read-only health and bandwidth check for the M1 remote sensor link."""

import argparse
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Imu, PointCloud2


def sensor_topics(optimized):
    prefix = '/remote' if optimized else ''
    return {
        f'{prefix}/front_lidar': PointCloud2,
        f'{prefix}/rear_lidar': PointCloud2,
        f'{prefix}/front_lidar/imu': Imu,
        f'{prefix}/rear_lidar/imu': Imu,
        f'{prefix}/front_camera/image_compressed': CompressedImage,
        f'{prefix}/rear_camera/image_compressed': CompressedImage,
    }


class SensorCheck(Node):
    def __init__(self, topics):
        super().__init__('m1_remote_sensor_check')
        self.samples = {topic: [] for topic in topics}
        self.validation_errors = {}
        self.metadata = {}
        self._subscriptions = [
            self.create_subscription(
                message_type,
                topic,
                self._callback(topic),
                qos_profile_sensor_data,
            )
            for topic, message_type in topics.items()
        ]

    def _callback(self, topic):
        def capture(message):
            if topic not in self.metadata:
                self._validate_message(topic, message)
            stamp = message.header.stamp
            stamp_seconds = stamp.sec + stamp.nanosec * 1e-9
            payload_bytes = len(getattr(message, 'data', b''))
            self.samples[topic].append((
                time.monotonic(),
                time.time(),
                stamp_seconds,
                payload_bytes,
            ))

        return capture

    def _validate_message(self, topic, message):
        if isinstance(message, PointCloud2):
            fields = tuple(field.name for field in message.fields)
            missing = sorted({'x', 'y', 'z', 'timestamp'} - set(fields))
            self.metadata[topic] = (
                f'{message.width}x{message.height}, fields={fields}'
            )
            if missing:
                self.validation_errors[topic] = (
                    'missing point fields: ' + ', '.join(missing)
                )
            elif not message.data:
                self.validation_errors[topic] = 'empty point-cloud payload'
        elif isinstance(message, CompressedImage):
            image_format = message.format.lower()
            self.metadata[topic] = f'format={message.format}'
            if 'jpeg' not in image_format and 'jpg' not in image_format:
                self.validation_errors[topic] = (
                    f'expected JPEG, received {message.format!r}'
                )
            elif not bytes(message.data[:2]) == b'\xff\xd8':
                self.validation_errors[topic] = 'invalid JPEG start marker'
        else:
            self.metadata[topic] = 'sensor_msgs/msg/Imu'

    def ready(self, minimum_samples):
        return all(
            len(samples) >= minimum_samples
            for samples in self.samples.values()
        )


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument('--timeout', type=float, default=12.0)
    parser.add_argument('--minimum-samples', type=int, default=3)
    parser.add_argument(
        '--optimized', action='store_true',
        help='check the C++ gateway /remote topics',
    )
    return parser.parse_args()


def describe(topic, samples):
    first_time = samples[0][0]
    last_time = samples[-1][0]
    span = last_time - first_time
    rate = (len(samples) - 1) / span if span > 0.0 else 0.0
    average_bytes = statistics.mean(sample[3] for sample in samples)
    payload_mbps = average_bytes * rate * 8.0 / 1e6
    age = samples[-1][1] - samples[-1][2]
    print(
        f'{topic:<38} OK  {rate:7.2f} Hz  '
        f'{average_bytes / 1024.0:8.1f} KiB/msg  '
        f'{payload_mbps:7.2f} Mbit/s  stamp_age={age:+.3f}s'
    )


def main():
    args = parse_args()
    if args.timeout <= 0.0:
        raise SystemExit('--timeout must be positive')
    if args.minimum_samples < 2:
        raise SystemExit('--minimum-samples must be at least 2')

    rclpy.init()
    topics = sensor_topics(args.optimized)
    node = SensorCheck(topics)
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline and not node.ready(
            args.minimum_samples
        ):
            rclpy.spin_once(node, timeout_sec=0.2)

        missing = []
        for topic, samples in node.samples.items():
            if len(samples) < args.minimum_samples:
                missing.append(topic)
                print(f'{topic:<38} MISSING ({len(samples)} samples)')
            else:
                describe(topic, samples)

        for topic, error in node.validation_errors.items():
            print(f'{topic:<38} INVALID: {error}')

        if missing or node.validation_errors:
            if missing:
                print('\nMissing required streams: ' + ', '.join(missing))
            if node.validation_errors:
                print(
                    '\nStreams with invalid payloads: '
                    + ', '.join(sorted(node.validation_errors))
                )
            return 1

        front_topic = (
            '/remote/front_lidar' if args.optimized else '/front_lidar'
        )
        front_age = node.samples[front_topic][-1][1] - (
            node.samples[front_topic][-1][2]
        )
        if abs(front_age) > 0.5:
            print(
                '\nWARNING: operator PC and robot ROS time differ by '
                f'{front_age:+.3f}s. Data transfer works, but RViz/TF and '
                'multi-sensor synchronization require a shared clock.'
            )
        print('\nAll required lidar, lidar-IMU, and compressed-camera streams received.')
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
