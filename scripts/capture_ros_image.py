#!/usr/bin/env python3
"""Capture one ROS Image or CompressedImage message without a GUI."""

import argparse
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


def decode_image(message):
    if isinstance(message, CompressedImage):
        return cv2.imdecode(
            np.frombuffer(message.data, dtype=np.uint8),
            cv2.IMREAD_UNCHANGED,
        )
    channels_by_encoding = {
        'mono8': 1,
        'bgr8': 3,
        'rgb8': 3,
        'bgra8': 4,
        'rgba8': 4,
    }
    channels = channels_by_encoding.get(message.encoding)
    if channels is None:
        raise ValueError('unsupported encoding: ' + message.encoding)
    row = np.frombuffer(message.data, dtype=np.uint8).reshape(
        message.height, message.step
    )
    packed = row[:, :message.width * channels]
    if channels == 1:
        return packed.reshape(message.height, message.width).copy()
    image = packed.reshape(message.height, message.width, channels).copy()
    if message.encoding == 'rgb8':
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    elif message.encoding == 'rgba8':
        image = cv2.cvtColor(image, cv2.COLOR_RGBA2BGRA)
    return image


class ImageCapture(Node):
    def __init__(self, topic, compressed):
        super().__init__('one_shot_image_capture')
        self.message = None
        message_type = CompressedImage if compressed else Image
        self.subscription = self.create_subscription(
            message_type, topic, self._callback, qos_profile_sensor_data
        )

    def _callback(self, message):
        if self.message is None:
            self.message = message


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('topic')
    parser.add_argument('output')
    parser.add_argument('--compressed', action='store_true')
    parser.add_argument('--timeout', type=float, default=10.0)
    args = parser.parse_args()

    rclpy.init()
    node = ImageCapture(args.topic, args.compressed)
    deadline = time.monotonic() + args.timeout
    try:
        while node.message is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if node.message is None:
            raise RuntimeError('timed out waiting for ' + args.topic)
        image = decode_image(node.message)
        if image is None or not cv2.imwrite(args.output, image):
            raise RuntimeError('failed to write ' + args.output)
        print(
            f'wrote {args.output}: {image.shape[1]}x{image.shape[0]} '
            f'from {args.topic}'
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
