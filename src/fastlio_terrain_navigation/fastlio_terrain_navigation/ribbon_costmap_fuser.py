"""Overlay camera-derived red-ribbon boundaries on the 2.5D terrain map."""

from collections import deque
import copy
import time

from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool

from .geometry import yaw_from_quaternion
from .ribbon_costmap_core import (
    fit_straight_track,
    fuse_straight_track_clusters,
    interpolate_planar_pose,
    overlay_boundary_tracks,
    transform_planar_points,
)


class RibbonCostmapFuser(Node):
    def __init__(self):
        super().__init__('ribbon_costmap_fuser')
        self.declare_parameter('terrain_costmap_topic', '/terrain_map/costmap')
        self.declare_parameter(
            'boundary_cloud_topic', '/red_boundary/boundary_cloud'
        )
        self.declare_parameter(
            'perception_valid_topic', '/red_boundary/perception_valid'
        )
        self.declare_parameter(
            'additional_boundary_cloud_topics', Parameter.Type.STRING_ARRAY
        )
        self.declare_parameter(
            'additional_perception_valid_topics', Parameter.Type.STRING_ARRAY
        )
        self.declare_parameter('source_mask_topics', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('odometry_topic', '/terrain/odometry_3d')
        self.declare_parameter(
            'output_costmap_topic', '/terrain_map/ribbon_costmap'
        )
        self.declare_parameter(
            'output_mask_topic', '/terrain_map/ribbon_mask'
        )
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('pose_timeout_s', 0.30)
        self.declare_parameter('pose_history_duration_s', 3.0)
        self.declare_parameter('maximum_pose_time_error_s', 0.10)
        self.declare_parameter('observation_ttl_s', 8.0)
        self.declare_parameter('boundary_thickness_m', 0.08)
        self.declare_parameter('clear_on_invalid', True)
        self.declare_parameter('minimum_observation_period_s', 0.50)
        self.declare_parameter('maximum_observations', 500)
        self.declare_parameter('maximum_track_models_per_source', 0)
        self.declare_parameter('fuse_straight_tracks', True)
        self.declare_parameter('line_cluster_maximum_angle_deg', 20.0)
        self.declare_parameter('line_cluster_maximum_offset_m', 0.60)
        self.declare_parameter('line_cluster_maximum_gap_m', 1.50)
        self.declare_parameter('line_cluster_fit_residual_m', 0.60)

        self.base_map = None
        self.pose = None
        self.pose_time = None
        self.pose_history = deque()
        boundary_topics = [str(
            self.get_parameter('boundary_cloud_topic').value
        )] + [
            str(topic) for topic in self.get_parameter(
                'additional_boundary_cloud_topics'
            ).value
        ]
        valid_topics = [str(
            self.get_parameter('perception_valid_topic').value
        )] + [
            str(topic) for topic in self.get_parameter(
                'additional_perception_valid_topics'
            ).value
        ]
        if len(boundary_topics) != len(valid_topics):
            raise ValueError(
                'boundary-cloud and perception-valid topic counts differ'
            )
        source_mask_topics = [
            str(topic) for topic in self.get_parameter(
                'source_mask_topics'
            ).value
        ]
        if source_mask_topics and len(source_mask_topics) != len(
            boundary_topics
        ):
            raise ValueError(
                'source-mask topic count must match boundary sources'
            )
        self.perception_valid = [False] * len(boundary_topics)
        self.observations = deque()
        self.persistent_boundary_mask = None
        self.persistent_track_clusters = [
            [] for _ in boundary_topics
        ]
        self.persistent_track_models = [
            [] for _ in boundary_topics
        ]
        self.last_observation_time = [None] * len(boundary_topics)
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.publisher = self.create_publisher(
            OccupancyGrid,
            self.get_parameter('output_costmap_topic').value,
            map_qos,
        )
        self.mask_publisher = self.create_publisher(
            OccupancyGrid,
            self.get_parameter('output_mask_topic').value,
            map_qos,
        )
        self.source_mask_publishers = [
            self.create_publisher(OccupancyGrid, topic, map_qos)
            for topic in source_mask_topics
        ]
        self.create_subscription(
            OccupancyGrid,
            self.get_parameter('terrain_costmap_topic').value,
            self._map_callback,
            map_qos,
        )
        for source_index, (boundary_topic, valid_topic) in enumerate(zip(
            boundary_topics, valid_topics
        )):
            self.create_subscription(
                PointCloud2,
                boundary_topic,
                lambda message, index=source_index: self._boundary_callback(
                    message, index
                ),
                5,
            )
            self.create_subscription(
                Bool,
                valid_topic,
                lambda message, index=source_index: self._valid_callback(
                    message, index
                ),
                5,
            )
        self.create_subscription(
            Odometry,
            self.get_parameter('odometry_topic').value,
            self._odometry_callback,
            20,
        )
        self.create_timer(0.25, self._publish)

    def _valid_callback(self, message, source_index=0):
        self.perception_valid[source_index] = bool(message.data)
        if (
            not self.perception_valid[source_index]
            and self.get_parameter('clear_on_invalid').value
        ):
            self.observations.clear()
            self._reset_persistent_tracks()

    def _reset_persistent_tracks(self):
        self.persistent_boundary_mask = None
        self.persistent_track_clusters = [
            [] for _ in self.perception_valid
        ]
        self.persistent_track_models = [
            [] for _ in self.perception_valid
        ]

    def _odometry_callback(self, message):
        if message.header.frame_id.lstrip('/') != str(
            self.get_parameter('map_frame').value
        ).lstrip('/'):
            return
        position = message.pose.pose.position
        stamp_ns = (
            int(message.header.stamp.sec) * 1_000_000_000
            + int(message.header.stamp.nanosec)
        )
        if stamp_ns <= 0:
            return
        self.pose = (
            position.x,
            position.y,
            yaw_from_quaternion(message.pose.pose.orientation),
        )
        self.pose_time = time.monotonic()
        sample = (stamp_ns, *self.pose)
        if (
            self.pose_history
            and stamp_ns < int(self.pose_history[-1][0])
        ):
            ordered = list(self.pose_history)
            ordered.append(sample)
            ordered.sort(key=lambda item: int(item[0]))
            self.pose_history = deque(ordered)
        else:
            self.pose_history.append(sample)
        duration_ns = int(round(
            max(
                0.1,
                float(self.get_parameter(
                    'pose_history_duration_s'
                ).value),
            ) * 1e9
        ))
        newest_stamp = int(self.pose_history[-1][0])
        while (
            self.pose_history
            and newest_stamp - int(self.pose_history[0][0]) > duration_ns
        ):
            self.pose_history.popleft()

    def _map_callback(self, message):
        expected = int(message.info.width) * int(message.info.height)
        if expected > 0 and len(message.data) == expected:
            shape = (int(message.info.height), int(message.info.width))
            source_costs = np.asarray(
                message.data, dtype=np.int16
            ).reshape(shape)
            if not np.any(source_costs >= 0):
                self.observations.clear()
                self._reset_persistent_tracks()
                self.last_observation_time = [
                    None for _ in self.last_observation_time
                ]
            if (
                self.persistent_boundary_mask is not None
                and self.persistent_boundary_mask.shape != shape
            ):
                self._reset_persistent_tracks()
            self.base_map = message
            self._publish()

    def _boundary_callback(self, message, source_index=0):
        now = time.monotonic()
        if (
            not self.perception_valid[source_index]
            or self.pose is None
            or self.pose_time is None
            or now - self.pose_time
            > float(self.get_parameter('pose_timeout_s').value)
            or message.header.frame_id.lstrip('/') != str(
                self.get_parameter('base_frame').value
            ).lstrip('/')
        ):
            return
        stamp_ns = (
            int(message.header.stamp.sec) * 1_000_000_000
            + int(message.header.stamp.nanosec)
        )
        pose = interpolate_planar_pose(
            self.pose_history,
            stamp_ns,
            float(self.get_parameter('maximum_pose_time_error_s').value),
        )
        if pose is None:
            self.get_logger().warning(
                'Ignoring ribbon cloud without time-aligned odometry',
                throttle_duration_sec=5.0,
            )
            return
        minimum_period = float(
            self.get_parameter('minimum_observation_period_s').value
        )
        if (
            self.last_observation_time[source_index] is not None
            and now - self.last_observation_time[source_index]
            < minimum_period
        ):
            return
        fields = {field.name for field in message.fields}
        if not {'x', 'y', 'z', 'intensity'}.issubset(fields):
            return
        raw = point_cloud2.read_points(
            message,
            field_names=('x', 'y', 'z', 'intensity'),
            skip_nans=True,
        )
        if raw.size == 0:
            return
        xyz = np.column_stack((raw['x'], raw['y'], raw['z']))
        intensity = np.asarray(raw['intensity']).reshape(-1)
        tracks = []
        for track_id in np.unique(intensity[np.isfinite(intensity)]):
            points = xyz[np.isclose(intensity, track_id)]
            if points.shape[0] >= 2:
                tracks.append(transform_planar_points(points, pose))
        if tracks:
            ttl = float(self.get_parameter('observation_ttl_s').value)
            if ttl <= 0.0 and self.base_map is not None:
                source = self.base_map
                shape = (
                    int(source.info.height), int(source.info.width)
                )
                persistent_tracks = tracks
                if self.get_parameter('fuse_straight_tracks').value:
                    (
                        self.persistent_track_clusters[source_index],
                        persistent_tracks,
                    ) = fuse_straight_track_clusters(
                        self.persistent_track_clusters[source_index],
                        tracks,
                        maximum_angle_deg=float(self.get_parameter(
                            'line_cluster_maximum_angle_deg'
                        ).value),
                        maximum_offset_m=float(self.get_parameter(
                            'line_cluster_maximum_offset_m'
                        ).value),
                        maximum_gap_m=float(self.get_parameter(
                            'line_cluster_maximum_gap_m'
                        ).value),
                        fit_residual_m=float(self.get_parameter(
                            'line_cluster_fit_residual_m'
                        ).value),
                        maximum_points_per_cluster=2 * max(
                            2,
                            int(self.get_parameter(
                                'maximum_observations'
                            ).value),
                        ),
                    )
                    maximum_models = int(self.get_parameter(
                        'maximum_track_models_per_source'
                    ).value)
                    if (
                        maximum_models == 1
                        and self.persistent_track_clusters[source_index]
                    ):
                        combined = np.vstack(
                            self.persistent_track_clusters[source_index]
                        )
                        maximum_points = 2 * max(
                            2,
                            int(self.get_parameter(
                                'maximum_observations'
                            ).value),
                        )
                        combined = combined[-maximum_points:]
                        model = fit_straight_track(
                            combined,
                            maximum_residual_m=float(self.get_parameter(
                                'line_cluster_fit_residual_m'
                            ).value),
                            minimum_span_m=0.05,
                            minimum_inlier_fraction=0.50,
                        )
                        if model.shape[0] >= 2:
                            self.persistent_track_clusters[
                                source_index
                            ] = [combined]
                            persistent_tracks = [model]
                    elif maximum_models > 1:
                        persistent_tracks = persistent_tracks[
                            :maximum_models
                        ]
                self.persistent_track_models[source_index] = list(
                    persistent_tracks
                )
                persistent_tracks = [
                    model
                    for source_models in self.persistent_track_models
                    for model in source_models
                ]
                seed = np.zeros(shape, dtype=np.int16)
                updated = overlay_boundary_tracks(
                    seed,
                    persistent_tracks,
                    float(source.info.resolution),
                    float(source.info.origin.position.x),
                    float(source.info.origin.position.y),
                    float(
                        self.get_parameter('boundary_thickness_m').value
                    ),
                )
                self.persistent_boundary_mask = updated >= 100
            else:
                self.observations.append((now, tracks))
                maximum = max(
                    1, int(
                        self.get_parameter('maximum_observations').value
                    )
                )
                while len(self.observations) > maximum:
                    self.observations.popleft()
            self.last_observation_time[source_index] = now
            self._publish()

    def _publish(self):
        if self.base_map is None:
            return
        now = time.monotonic()
        ttl = float(self.get_parameter('observation_ttl_s').value)
        while (
            ttl > 0.0
            and self.observations
            and now - self.observations[0][0] > ttl
        ):
            self.observations.popleft()
        source = self.base_map
        costs = np.asarray(source.data, dtype=np.int16).reshape(
            int(source.info.height), int(source.info.width)
        )
        if ttl <= 0.0 and self.persistent_boundary_mask is not None:
            fused = costs.copy()
            fused[self.persistent_boundary_mask] = 100
        else:
            tracks = [
                track for _, pair in self.observations for track in pair
            ]
            fused = overlay_boundary_tracks(
                costs,
                tracks,
                float(source.info.resolution),
                float(source.info.origin.position.x),
                float(source.info.origin.position.y),
                float(self.get_parameter('boundary_thickness_m').value),
            )
        output = copy.deepcopy(source)
        output.header.stamp = self.get_clock().now().to_msg()
        output.data = fused.astype(np.int8).ravel().tolist()
        self.publisher.publish(output)

        if ttl <= 0.0 and self.persistent_boundary_mask is not None:
            mask = self.persistent_boundary_mask
        else:
            tracks = [
                track for _, pair in self.observations for track in pair
            ]
            seed = np.zeros_like(costs, dtype=np.int16)
            mask = overlay_boundary_tracks(
                seed,
                tracks,
                float(source.info.resolution),
                float(source.info.origin.position.x),
                float(source.info.origin.position.y),
                float(self.get_parameter('boundary_thickness_m').value),
            ) >= 100
        mask_output = copy.deepcopy(source)
        mask_output.header.stamp = output.header.stamp
        mask_output.data = np.where(mask, 100, 0).astype(
            np.int8
        ).ravel().tolist()
        self.mask_publisher.publish(mask_output)

        for publisher, models in zip(
            self.source_mask_publishers, self.persistent_track_models
        ):
            seed = np.zeros_like(costs, dtype=np.int16)
            source_mask = overlay_boundary_tracks(
                seed,
                models,
                float(source.info.resolution),
                float(source.info.origin.position.x),
                float(source.info.origin.position.y),
                float(self.get_parameter('boundary_thickness_m').value),
            ) >= 100
            source_output = copy.deepcopy(source)
            source_output.header.stamp = output.header.stamp
            source_output.data = np.where(source_mask, 100, 0).astype(
                np.int8
            ).ravel().tolist()
            publisher.publish(source_output)


def main(args=None):
    rclpy.init(args=args)
    node = RibbonCostmapFuser()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
