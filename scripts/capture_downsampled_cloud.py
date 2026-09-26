#!/usr/bin/env python3
"""Capture and render one ROS PointCloud2 frame."""

import argparse
import time

import numpy as np


def write_binary_ply(output_path, points, fields):
    """Write XYZ and optional intensity as a compact binary PLY file."""
    has_intensity = 'intensity' in fields and points.shape[1] >= 4
    dtype_fields = [('x', '<f4'), ('y', '<f4'), ('z', '<f4')]
    if has_intensity:
        dtype_fields.append(('intensity', '<f4'))
    packed = np.empty(points.shape[0], dtype=np.dtype(dtype_fields))
    for index, name in enumerate(('x', 'y', 'z')):
        packed[name] = points[:, index]
    if has_intensity:
        packed['intensity'] = points[:, fields.index('intensity')]
    properties = '\n'.join(
        f'property float {name}' for name, _dtype in dtype_fields
    )
    header = (
        'ply\nformat binary_little_endian 1.0\n'
        f'element vertex {points.shape[0]}\n'
        f'{properties}\nend_header\n'
    ).encode('ascii')
    with open(output_path, 'wb') as output:
        output.write(header)
        packed.tofile(output)


def capture(topic, output_path, timeout, ply_output=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2

    class CloudCapture(Node):
        def __init__(self):
            super().__init__('downsampled_cloud_capture')
            self.message = None
            self.subscription = self.create_subscription(
                PointCloud2, topic, self._callback, qos_profile_sensor_data
            )

        def _callback(self, message):
            self.message = message

    rclpy.init()
    node = CloudCapture()
    deadline = time.monotonic() + float(timeout)
    try:
        while node.message is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if node.message is None:
            raise RuntimeError(f'timed out waiting for {topic}')
        message = node.message
        available = {field.name for field in message.fields}
        fields = tuple(
            name for name in ('x', 'y', 'z', 'intensity')
            if name in available
        )
        if fields[:3] != ('x', 'y', 'z'):
            raise RuntimeError('cloud does not contain x/y/z fields')
        cloud = point_cloud2.read_points(
            message, field_names=fields, skip_nans=True
        )
        columns = [np.asarray(cloud[name], dtype=np.float32) for name in fields]
        points = np.column_stack(columns)
        np.savez_compressed(
            output_path,
            points=points,
            fields=np.asarray(fields),
            frame_id=np.asarray(message.header.frame_id),
            stamp=np.asarray((
                message.header.stamp.sec,
                message.header.stamp.nanosec,
            ), dtype=np.int64),
        )
        if ply_output:
            write_binary_ply(ply_output, points, fields)
        print(
            f'captured {points.shape[0]} points from {topic} '
            f'in frame {message.header.frame_id} to {output_path}'
        )
        if ply_output:
            print(f'wrote {ply_output}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def render(input_path, output_path, maximum_points):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    snapshot = np.load(input_path)
    points = np.asarray(snapshot['points'], dtype=np.float32)
    points = points[np.isfinite(points[:, :3]).all(axis=1)]
    if not points.size:
        raise RuntimeError('point-cloud snapshot is empty')
    if points.shape[0] > maximum_points:
        indices = np.linspace(
            0, points.shape[0] - 1, maximum_points, dtype=np.int64
        )
        display = points[indices]
    else:
        display = points

    xyz = display[:, :3]
    low = np.percentile(points[:, :3], 0.5, axis=0)
    high = np.percentile(points[:, :3], 99.5, axis=0)
    spans = np.maximum(high - low, 0.2)
    padding = spans * np.asarray((0.04, 0.04, 0.10))
    limits = tuple(zip(low - padding, high + padding))
    z_low, z_high = np.percentile(points[:, 2], (2.0, 98.0))
    if abs(float(z_high - z_low)) < 1e-4:
        z_high = z_low + 1e-3

    fig = plt.figure(figsize=(15, 7.8), constrained_layout=True)
    fig.patch.set_facecolor('#eef1f4')
    views = (
        ('Oblique view - true scale', 28, -58, 1.0),
        ('Side view - Z display x3', 16, -8, 3.0),
    )
    scatter = None
    for index, (title, elevation, azimuth, z_scale) in enumerate(views, 1):
        axis = fig.add_subplot(1, 2, index, projection='3d')
        axis.set_facecolor('#f8fafc')
        scatter = axis.scatter(
            xyz[:, 0], xyz[:, 1], xyz[:, 2],
            c=xyz[:, 2], cmap='turbo', vmin=z_low, vmax=z_high,
            s=2.2, alpha=0.88, linewidths=0, rasterized=True,
        )
        axis.set_xlim(*limits[0])
        axis.set_ylim(*limits[1])
        axis.set_zlim(*limits[2])
        axis.set_box_aspect((spans[0], spans[1], spans[2] * z_scale))
        axis.view_init(elev=elevation, azim=azimuth)
        axis.set_title(title, fontsize=13, weight='bold', pad=12)
        axis.set_xlabel('x (m)', labelpad=8)
        axis.set_ylabel('y (m)', labelpad=8)
        axis.set_zlabel('z (m)', labelpad=6)
        axis.grid(True, alpha=0.25)

    colorbar = fig.colorbar(scatter, ax=fig.axes, shrink=0.72, pad=0.02)
    colorbar.set_label('Height z (m)')
    stamp = snapshot['stamp']
    frame_id = str(snapshot['frame_id'])
    fig.suptitle(
        'X30 voxel-downsampled 3D point cloud\n'
        f'{points.shape[0]} points | frame {frame_id} | '
        f'ROS time {int(stamp[0])}.{int(stamp[1]):09d}',
        fontsize=16,
        weight='bold',
    )
    fig.savefig(output_path, dpi=180, facecolor=fig.get_facecolor())
    print(f'rendered {output_path}')


def main():
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--capture', metavar='OUTPUT_NPZ')
    mode.add_argument('--render', metavar='INPUT_NPZ')
    parser.add_argument(
        '--topic', default='/terrain_map/downsampled_cloud'
    )
    parser.add_argument('--output')
    parser.add_argument('--ply-output')
    parser.add_argument('--timeout', type=float, default=15.0)
    parser.add_argument('--maximum-points', type=int, default=50000)
    args = parser.parse_args()
    if args.capture:
        capture(args.topic, args.capture, args.timeout, args.ply_output)
    elif not args.output:
        parser.error('--output is required with --render')
    else:
        render(args.render, args.output, max(100, args.maximum_points))


if __name__ == '__main__':
    main()
