#!/usr/bin/env python3
"""Capture ROS terrain layers or render a compact 2.5D map snapshot."""

import argparse
import math
import time

import numpy as np


LAYER_TOPICS = {
    'elevation': '/terrain_map/elevation',
    'slope': '/terrain_map/slope',
    'roughness': '/terrain_map/roughness',
    'step': '/terrain_map/step',
}


def capture(output_path, timeout):
    import rclpy
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2

    map_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    live_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )

    class SnapshotNode(Node):
        def __init__(self):
            super().__init__('terrain_map_snapshot_exporter')
            self.layers = {}
            self.costmap = None
            self.ribbon_costmap = None
            self.ribbon_mask = None
            self.ribbon_front_mask = None
            self.ribbon_rear_mask = None
            self.cliff_mask = None
            self.overhang_mask = None
            self.odom = None
            self.path = None
            self._subscription_handles = []
            for name, topic in LAYER_TOPICS.items():
                callback = lambda msg, layer=name: self.cloud_cb(layer, msg)
                self._subscription_handles.append(self.create_subscription(
                    PointCloud2, topic, callback, map_qos
                ))
            self._subscription_handles.append(self.create_subscription(
                OccupancyGrid, '/terrain_map/costmap', self.costmap_cb, map_qos
            ))
            self._subscription_handles.append(self.create_subscription(
                OccupancyGrid, '/terrain_map/ribbon_costmap',
                self.ribbon_costmap_cb, map_qos
            ))
            self._subscription_handles.append(self.create_subscription(
                OccupancyGrid, '/terrain_map/ribbon_mask',
                self.ribbon_mask_cb, map_qos
            ))
            self._subscription_handles.append(self.create_subscription(
                OccupancyGrid, '/terrain_map/ribbon_front_mask',
                self.ribbon_front_mask_cb, map_qos
            ))
            self._subscription_handles.append(self.create_subscription(
                OccupancyGrid, '/terrain_map/ribbon_rear_mask',
                self.ribbon_rear_mask_cb, map_qos
            ))
            self._subscription_handles.append(self.create_subscription(
                OccupancyGrid, '/terrain_map/cliff_mask', self.cliff_cb, map_qos
            ))
            self._subscription_handles.append(self.create_subscription(
                OccupancyGrid, '/terrain_map/overhang_mask',
                self.overhang_cb, map_qos
            ))
            self._subscription_handles.append(self.create_subscription(
                Odometry, '/odom/current_pose', self.odom_cb, live_qos
            ))
            self._subscription_handles.append(self.create_subscription(
                Path, '/terrain_path_3d', self.path_cb, live_qos
            ))

        def cloud_cb(self, name, message):
            points = point_cloud2.read_points(
                message,
                field_names=('x', 'y', 'z', 'intensity'),
                skip_nans=True,
            )
            if points.dtype.names:
                array = np.column_stack([
                    points[field] for field in ('x', 'y', 'z', 'intensity')
                ])
            else:
                array = np.asarray(points).reshape(-1, 4)
            self.layers[name] = np.asarray(array, dtype=np.float32)

        def costmap_cb(self, message):
            self.costmap = message

        def ribbon_costmap_cb(self, message):
            self.ribbon_costmap = message

        def ribbon_mask_cb(self, message):
            self.ribbon_mask = message

        def ribbon_front_mask_cb(self, message):
            self.ribbon_front_mask = message

        def ribbon_rear_mask_cb(self, message):
            self.ribbon_rear_mask = message

        def cliff_cb(self, message):
            self.cliff_mask = message

        def overhang_cb(self, message):
            self.overhang_mask = message

        def odom_cb(self, message):
            self.odom = message

        def path_cb(self, message):
            self.path = message

        def ready(self):
            return (
                all(name in self.layers for name in LAYER_TOPICS)
                and self.costmap is not None
                and self.odom is not None
            )

    rclpy.init()
    node = SnapshotNode()
    deadline = time.monotonic() + timeout
    try:
        while time.monotonic() < deadline and not node.ready():
            rclpy.spin_once(node, timeout_sec=0.2)
        if not node.ready():
            missing = [
                name for name in LAYER_TOPICS if name not in node.layers
            ]
            if node.costmap is None:
                missing.append('costmap')
            if node.odom is None:
                missing.append('odometry')
            raise RuntimeError('timed out waiting for: ' + ', '.join(missing))

        settle_deadline = min(deadline, time.monotonic() + 1.0)
        while time.monotonic() < settle_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

        grid = node.costmap
        pose = node.odom.pose.pose
        path_xyz = np.empty((0, 3), dtype=np.float32)
        if node.path is not None:
            path_xyz = np.asarray([
                [p.pose.position.x, p.pose.position.y, p.pose.position.z]
                for p in node.path.poses
            ], dtype=np.float32).reshape(-1, 3)
        payload = {
            **{f'layer_{name}': value
               for name, value in node.layers.items()},
            'costmap': np.asarray(grid.data, dtype=np.int16).reshape(
                grid.info.height, grid.info.width
            ),
            'resolution': np.float32(grid.info.resolution),
            'origin': np.asarray([
                grid.info.origin.position.x,
                grid.info.origin.position.y,
            ], dtype=np.float32),
            'robot_pose': np.asarray([
                pose.position.x, pose.position.y, pose.position.z,
                pose.orientation.x, pose.orientation.y,
                pose.orientation.z, pose.orientation.w,
            ], dtype=np.float64),
            'path_xyz': path_xyz,
            'frame_id': np.asarray(grid.header.frame_id),
            'stamp': np.asarray([
                grid.header.stamp.sec, grid.header.stamp.nanosec
            ], dtype=np.int64),
        }
        for key, message in (
            ('ribbon_costmap', node.ribbon_costmap),
            ('ribbon_mask', node.ribbon_mask),
            ('ribbon_front_mask', node.ribbon_front_mask),
            ('ribbon_rear_mask', node.ribbon_rear_mask),
            ('cliff_mask', node.cliff_mask),
            ('overhang_mask', node.overhang_mask),
        ):
            if message is not None:
                payload[key] = np.asarray(
                    message.data, dtype=np.int16
                ).reshape(message.info.height, message.info.width)
        np.savez_compressed(output_path, **payload)
        print(
            f'captured {node.layers["elevation"].shape[0]} terrain cells '
            f'to {output_path}'
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


def quaternion_yaw(quaternion):
    x, y, z, w = quaternion
    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )


def robust_limits(values, fallback):
    finite = values[np.isfinite(values)]
    if finite.size == 0:
        return fallback
    low, high = np.percentile(finite, [2.0, 98.0])
    if math.isclose(float(low), float(high), abs_tol=1e-6):
        high = low + 1e-3
    return float(low), float(high)


def render(input_path, output_path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap

    snapshot = np.load(input_path)
    terrain_costmap = snapshot['costmap']
    costmap = (
        snapshot['ribbon_costmap']
        if 'ribbon_costmap' in snapshot else terrain_costmap
    )
    height, width = terrain_costmap.shape
    resolution = float(snapshot['resolution'])
    origin_x, origin_y = snapshot['origin']
    extent = (
        float(origin_x), float(origin_x + width * resolution),
        float(origin_y), float(origin_y + height * resolution),
    )

    def rasterize(points, value_column=3):
        raster = np.full((height, width), np.nan, dtype=np.float32)
        if not points.size:
            return raster
        columns = np.floor((points[:, 0] - origin_x) / resolution).astype(int)
        rows = np.floor((points[:, 1] - origin_y) / resolution).astype(int)
        valid = (
            (rows >= 0) & (rows < height)
            & (columns >= 0) & (columns < width)
        )
        raster[rows[valid], columns[valid]] = points[valid, value_column]
        return raster

    elevation = rasterize(snapshot['layer_elevation'], value_column=2)
    slope = rasterize(snapshot['layer_slope'])
    roughness = rasterize(snapshot['layer_roughness'])
    step = rasterize(snapshot['layer_step'])
    known = np.isfinite(elevation)
    ribbon_cells = (
        snapshot['ribbon_mask'] > 0
        if 'ribbon_mask' in snapshot
        else (
            (costmap >= 100)
            & ((terrain_costmap < 100) | (terrain_costmap < 0))
        )
    )
    front_ribbon_cells = (
        snapshot['ribbon_front_mask'] > 0
        if 'ribbon_front_mask' in snapshot else None
    )
    rear_ribbon_cells = (
        snapshot['ribbon_rear_mask'] > 0
        if 'ribbon_rear_mask' in snapshot else None
    )
    if not np.any(known):
        raise RuntimeError('snapshot contains no known elevation cells')

    ys, xs = np.nonzero(known)
    margin_cells = max(8, int(round(1.5 / resolution)))
    row_min = max(0, int(ys.min()) - margin_cells)
    row_max = min(height - 1, int(ys.max()) + margin_cells)
    col_min = max(0, int(xs.min()) - margin_cells)
    col_max = min(width - 1, int(xs.max()) + margin_cells)
    view_extent = (
        float(origin_x + col_min * resolution),
        float(origin_x + (col_max + 1) * resolution),
        float(origin_y + row_min * resolution),
        float(origin_y + (row_max + 1) * resolution),
    )

    panels = [
        ('Elevation', elevation, 'terrain', 'm', robust_limits(elevation, (-0.5, 0.5))),
        ('Slope', slope, 'magma', 'deg', (0.0, max(35.0, robust_limits(slope, (0.0, 35.0))[1]))),
        ('Roughness', roughness, 'viridis', 'm', (0.0, max(0.10, robust_limits(roughness, (0.0, 0.1))[1]))),
        ('Traversability cost', np.where(costmap >= 0, costmap, np.nan), 'inferno', 'cost', (0.0, 100.0)),
    ]
    robot = snapshot['robot_pose']
    yaw = quaternion_yaw(robot[3:7])
    path = snapshot['path_xyz']

    fig, axes = plt.subplots(2, 2, figsize=(14, 11), constrained_layout=True)
    fig.patch.set_facecolor('#f4f6f8')
    for axis, (title, raster, cmap_name, unit, limits) in zip(axes.flat, panels):
        cmap = plt.get_cmap(cmap_name).copy()
        cmap.set_bad('#d9dde2')
        image = axis.imshow(
            raster,
            origin='lower',
            extent=extent,
            interpolation='nearest',
            cmap=cmap,
            vmin=limits[0],
            vmax=limits[1],
        )
        if 'cliff_mask' in snapshot:
            cliff_values = snapshot['cliff_mask']
            if np.any(cliff_values > 0):
                axis.contour(
                    (cliff_values > 0).astype(np.uint8),
                    levels=[0.5], colors='#00e5ff', linewidths=1.2,
                    origin='lower', extent=extent,
                )
        if 'overhang_mask' in snapshot:
            overhang_values = snapshot['overhang_mask']
            if np.any(overhang_values > 0):
                axis.contour(
                    (overhang_values > 0).astype(np.uint8),
                    levels=[0.5], colors='#ff2e63', linewidths=1.2,
                    origin='lower', extent=extent,
                )
        has_source_masks = (
            front_ribbon_cells is not None
            or rear_ribbon_cells is not None
        )
        if np.any(ribbon_cells) and not has_source_masks:
            axis.contourf(
                ribbon_cells.astype(np.uint8),
                levels=[0.5, 1.5], colors=['#ff1744'], alpha=0.92,
                origin='lower', extent=extent, zorder=7,
            )
        if (
            front_ribbon_cells is not None
            and np.any(front_ribbon_cells)
        ):
            axis.contourf(
                front_ribbon_cells.astype(np.uint8),
                levels=[0.5, 1.5], colors=['#ff1744'], alpha=0.92,
                origin='lower', extent=extent, zorder=7,
            )
        if rear_ribbon_cells is not None and np.any(rear_ribbon_cells):
            axis.contourf(
                rear_ribbon_cells.astype(np.uint8),
                levels=[0.5, 1.5], colors=['#ff9100'], alpha=0.92,
                origin='lower', extent=extent, zorder=7,
            )
        if path.size:
            axis.plot(path[:, 0], path[:, 1], color='#00b8d4', linewidth=2.0,
                      label='3D path')
        arrow_length = 0.8
        axis.arrow(
            robot[0], robot[1],
            arrow_length * math.cos(yaw), arrow_length * math.sin(yaw),
            width=0.04, head_width=0.22, head_length=0.26,
            facecolor='white', edgecolor='black', linewidth=0.8,
            length_includes_head=True, zorder=8,
        )
        axis.scatter([robot[0]], [robot[1]], s=70, c='#2b7cff',
                     edgecolors='white', linewidths=1.2, zorder=9,
                     label='robot')
        axis.set_xlim(view_extent[0], view_extent[1])
        axis.set_ylim(view_extent[2], view_extent[3])
        axis.set_aspect('equal')
        axis.set_title(title, fontsize=13, weight='bold')
        axis.set_xlabel('x (m)')
        axis.set_ylabel('y (m)')
        axis.grid(color='white', alpha=0.18, linewidth=0.5)
        colorbar = fig.colorbar(image, ax=axis, shrink=0.88, pad=0.02)
        colorbar.set_label(unit)

    known_count = int(np.count_nonzero(known))
    timestamp = snapshot['stamp']
    fig.suptitle(
        'X30 Real-Robot 2.5D Terrain Map\n'
        f'{known_count} observed cells | {resolution:.2f} m resolution | '
        f'robot ({robot[0]:.2f}, {robot[1]:.2f}, {robot[2]:.2f}) m | '
        f'ROS time {int(timestamp[0])}.{int(timestamp[1]):09d}',
        fontsize=16,
        weight='bold',
    )
    fig.text(
        0.5, 0.005,
        'Gray: unknown   Red: front ribbon   Orange: rear ribbon   '
        'Cyan contour: cliff   Pink contour: overhang   Arrow: robot heading',
        ha='center', va='bottom', fontsize=10, color='#374151',
    )
    fig.savefig(output_path, dpi=170, facecolor=fig.get_facecolor())
    print(f'rendered {output_path}')


def main():
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--capture', metavar='OUTPUT_NPZ')
    mode.add_argument('--render', metavar='INPUT_NPZ')
    parser.add_argument('--output', help='PNG output used with --render')
    parser.add_argument('--timeout', type=float, default=15.0)
    args = parser.parse_args()
    if args.capture:
        capture(args.capture, args.timeout)
        return
    if not args.output:
        parser.error('--output is required with --render')
    render(args.render, args.output)


if __name__ == '__main__':
    main()
