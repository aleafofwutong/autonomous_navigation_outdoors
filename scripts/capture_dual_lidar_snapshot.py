#!/usr/bin/env python3
"""Capture synchronized-enough dual lidar snapshots without commanding the robot."""

import argparse
import json
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class SnapshotNode(Node):
    def __init__(self, frames_per_lidar):
        super().__init__('dual_lidar_snapshot')
        self.frames_per_lidar = frames_per_lidar
        self.clouds = {'front': [], 'rear': []}
        self.cloud_metadata = {'front': [], 'rear': []}
        self.odometry = None
        self.create_subscription(
            PointCloud2,
            '/front_lidar',
            lambda message: self._capture_cloud('front', message),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            PointCloud2,
            '/rear_lidar',
            lambda message: self._capture_cloud('rear', message),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry,
            '/odom/current_pose',
            self._capture_odometry,
            10,
        )

    def _capture_cloud(self, name, message):
        if len(self.clouds[name]) >= self.frames_per_lidar:
            return
        fields = ('x', 'y', 'z', 'intensity')
        structured = point_cloud2.read_points(
            message,
            field_names=fields,
            skip_nans=True,
        )
        points = np.column_stack([structured[field] for field in fields])
        points = np.asarray(points, dtype=np.float32).reshape(-1, 4)
        finite = np.isfinite(points).all(axis=1)
        self.clouds[name].append(np.ascontiguousarray(points[finite]))
        stamp = message.header.stamp
        self.cloud_metadata[name].append({
            'frame_id': message.header.frame_id,
            'sensor_stamp_ns': stamp.sec * 1_000_000_000 + stamp.nanosec,
            'receipt_stamp_ns': self.get_clock().now().nanoseconds,
            'height': message.height,
            'width': message.width,
        })
        self.get_logger().info(
            f'captured {name} frame {len(self.clouds[name])}/'
            f'{self.frames_per_lidar}: {points.shape[0]} finite points'
        )

    def _capture_odometry(self, message):
        pose = message.pose.pose
        self.odometry = {
            'frame_id': message.header.frame_id,
            'child_frame_id': message.child_frame_id,
            'stamp_ns': (
                message.header.stamp.sec * 1_000_000_000
                + message.header.stamp.nanosec
            ),
            'position': [pose.position.x, pose.position.y, pose.position.z],
            'orientation_xyzw': [
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            ],
        }

    @property
    def complete(self):
        return all(
            len(clouds) >= self.frames_per_lidar
            for clouds in self.clouds.values()
        ) and self.odometry is not None


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--frames-per-lidar', type=int, default=2)
    parser.add_argument('--timeout', type=float, default=20.0)
    return parser.parse_args()


def main():
    args = parse_args()
    if args.frames_per_lidar < 1:
        raise SystemExit('--frames-per-lidar must be at least 1')
    rclpy.init()
    node = SnapshotNode(args.frames_per_lidar)
    deadline = time.monotonic() + args.timeout
    try:
        while not node.complete and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not node.complete:
            counts = {name: len(value) for name, value in node.clouds.items()}
            raise RuntimeError(
                f'capture timed out; cloud frame counts={counts}, '
                f'odometry={node.odometry is not None}'
            )

        metadata = {
            'capture_clock_ns': node.get_clock().now().nanoseconds,
            'clouds': node.cloud_metadata,
            'odometry': node.odometry,
        }
        np.savez_compressed(
            args.output,
            front=np.concatenate(node.clouds['front']),
            rear=np.concatenate(node.clouds['rear']),
            metadata=np.array(json.dumps(metadata)),
        )
        node.get_logger().info(f'wrote {args.output}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
