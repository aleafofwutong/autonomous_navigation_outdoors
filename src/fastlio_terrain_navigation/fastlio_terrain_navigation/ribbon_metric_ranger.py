"""ROS node producing fail-closed metric ribbon clouds from stereo or depth."""

from threading import Lock
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import Bool, Header, String
from tf2_ros import Buffer, TransformException, TransformListener

from .pointcloud_utils import make_xyzi_cloud
from .red_boundary_core import (
    RedBoundaryConfig,
    filter_ribbon_components,
    red_mask_bgr,
)
from .ribbon_range_core import (
    depth_ribbon_tracks,
    quaternion_matrix_xyzw,
    sparse_stereo_ribbon_tracks,
    transform_tracks,
)


def _stamp_ns(message) -> int:
    return (
        int(message.header.stamp.sec) * 1_000_000_000
        + int(message.header.stamp.nanosec)
    )


class RibbonMetricRanger(Node):
    def __init__(self):
        super().__init__('ribbon_metric_ranger')
        self._declare_parameters()
        self.mode = str(self.get_parameter('mode').value).strip().lower()
        if self.mode not in ('stereo', 'depth'):
            raise ValueError('mode must be stereo or depth')
        cv2.setNumThreads(max(
            1, int(self.get_parameter('opencv_threads').value)
        ))
        self.bridge = CvBridge()
        self.lock = Lock()
        self.primary_info = None
        self.auxiliary_info = None
        self.auxiliary_message = None
        self.auxiliary_monotonic = None
        self.tf_buffer = Buffer(cache_time=Duration(seconds=3.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cloud_publisher = self.create_publisher(
            PointCloud2,
            str(self.get_parameter('output_cloud_topic').value),
            2,
        )
        self.valid_publisher = self.create_publisher(
            Bool, str(self.get_parameter('valid_topic').value), 5
        )
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.status_publisher = self.create_publisher(
            String, str(self.get_parameter('status_topic').value), status_qos
        )
        self.debug_publisher = self.create_publisher(
            Image,
            str(self.get_parameter('debug_image_topic').value),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CameraInfo,
            str(self.get_parameter('primary_camera_info_topic').value),
            self._primary_info_callback,
            qos_profile_sensor_data,
        )
        auxiliary_info_topic = (
            str(self.get_parameter('secondary_camera_info_topic').value)
            if self.mode == 'stereo'
            else str(self.get_parameter('depth_camera_info_topic').value)
        )
        auxiliary_image_topic = (
            str(self.get_parameter('secondary_image_topic').value)
            if self.mode == 'stereo'
            else str(self.get_parameter('depth_image_topic').value)
        )
        self.create_subscription(
            CameraInfo,
            auxiliary_info_topic,
            self._auxiliary_info_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            auxiliary_image_topic,
            self._auxiliary_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            str(self.get_parameter('primary_image_topic').value),
            self._primary_callback,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            'Ribbon metric ranger ready: mode=%s motion_output=none '
            'fail_closed=true' % self.mode
        )

    def _declare_parameters(self):
        self.declare_parameter('mode', 'depth')
        self.declare_parameter('primary_image_topic', '/front_camera/image')
        self.declare_parameter(
            'primary_camera_info_topic', '/front_camera/camera_info'
        )
        self.declare_parameter(
            'secondary_image_topic', '/camera/color/image_raw'
        )
        self.declare_parameter(
            'secondary_camera_info_topic', '/camera/color/camera_info'
        )
        self.declare_parameter('depth_image_topic', '/camera/depth/image_raw')
        self.declare_parameter(
            'depth_camera_info_topic', '/camera/depth/camera_info'
        )
        self.declare_parameter(
            'output_cloud_topic', '/red_boundary/ranged_boundary_cloud'
        )
        self.declare_parameter('valid_topic', '/red_boundary/range_valid')
        self.declare_parameter('status_topic', '/red_boundary/range_status')
        self.declare_parameter(
            'debug_image_topic', '/red_boundary/range_debug_image'
        )
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('maximum_sync_offset_s', 0.08)
        self.declare_parameter('auxiliary_timeout_s', 0.35)
        self.declare_parameter('extrinsics_verified', False)
        self.declare_parameter('use_tf_extrinsics', True)
        # This 5 cm vertical baseline is only an installation seed. It must be
        # replaced by calibrated TF before extrinsics_verified is enabled.
        self.declare_parameter(
            'auxiliary_to_primary_translation_xyz', [0.0, -0.05, 0.0]
        )
        self.declare_parameter(
            'auxiliary_to_primary_quaternion_xyzw', [0.0, 0.0, 0.0, 1.0]
        )
        self.declare_parameter(
            'primary_to_base_translation_xyz', [0.30, 0.0, 0.65]
        )
        self.declare_parameter(
            'primary_to_base_quaternion_xyzw', [0.5, -0.5, 0.5, -0.5]
        )
        self.declare_parameter('processing_width', 960)
        self.declare_parameter('opencv_threads', 1)
        self.declare_parameter('sample_spacing_px', 12.0)
        self.declare_parameter('minimum_range_m', 0.30)
        self.declare_parameter('maximum_range_m', 12.0)
        self.declare_parameter('minimum_points_per_track', 4)
        self.declare_parameter('minimum_match_fraction', 0.25)
        self.declare_parameter('minimum_range_confidence', 0.25)
        self.declare_parameter('maximum_tracks', 4)
        self.declare_parameter('epipolar_tolerance_px', 2.5)
        self.declare_parameter('maximum_reprojection_error_px', 2.0)
        self.declare_parameter('minimum_ray_angle_deg', 0.15)
        self.declare_parameter('stereo_patch_radius', 4)
        self.declare_parameter('depth_scale', 0.001)
        self.declare_parameter('depth_sampling_stride', 1)
        self.declare_parameter('depth_association_radius_px', 4)
        self.declare_parameter('maximum_local_depth_spread_m', 0.30)
        self.declare_parameter('filter_ribbon_height', True)
        self.declare_parameter('expected_ribbon_height_m', 0.80)
        self.declare_parameter('ribbon_height_tolerance_m', 0.40)
        defaults = RedBoundaryConfig()
        for name in RedBoundaryConfig.__dataclass_fields__:
            self.declare_parameter(name, getattr(defaults, name))

    def _detector_config(self):
        return RedBoundaryConfig(**{
            name: self.get_parameter(name).value
            for name in RedBoundaryConfig.__dataclass_fields__
        })

    def _primary_info_callback(self, message):
        if self._valid_camera_info(message):
            with self.lock:
                self.primary_info = message

    def _auxiliary_info_callback(self, message):
        if self._valid_camera_info(message):
            with self.lock:
                self.auxiliary_info = message

    @staticmethod
    def _valid_camera_info(message):
        return (
            len(message.k) == 9
            and message.k[0] > 0.0
            and message.k[4] > 0.0
            and message.width > 0
            and message.height > 0
            and bool(message.header.frame_id)
        )

    def _auxiliary_callback(self, message):
        with self.lock:
            self.auxiliary_message = message
            self.auxiliary_monotonic = time.monotonic()

    @staticmethod
    def _scaled_intrinsics(info, width, height):
        scale_x = float(width) / max(int(info.width), 1)
        scale_y = float(height) / max(int(info.height), 1)
        return (
            float(info.k[0]) * scale_x,
            float(info.k[4]) * scale_y,
            float(info.k[2]) * scale_x,
            float(info.k[5]) * scale_y,
        )

    def _prepare_bgr(self, message, info):
        image = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
        maximum_width = int(self.get_parameter('processing_width').value)
        if maximum_width > 0 and image.shape[1] > maximum_width:
            scale = maximum_width / float(image.shape[1])
            image = cv2.resize(
                image,
                (maximum_width, int(round(image.shape[0] * scale))),
                interpolation=cv2.INTER_AREA,
            )
        intrinsics = self._scaled_intrinsics(
            info, image.shape[1], image.shape[0]
        )
        distortion = np.asarray(info.d, dtype=np.float64)
        if distortion.size and np.max(np.abs(distortion)) > 1e-9:
            matrix = np.asarray((
                (intrinsics[0], 0.0, intrinsics[2]),
                (0.0, intrinsics[1], intrinsics[3]),
                (0.0, 0.0, 1.0),
            ))
            image = cv2.undistort(image, matrix, distortion, None, matrix)
        return image, intrinsics

    def _prepare_depth(self, message, info):
        if message.encoding not in ('16UC1', 'mono16', '32FC1'):
            raise ValueError('unsupported depth encoding: ' + message.encoding)
        desired = '32FC1' if message.encoding == '32FC1' else 'passthrough'
        depth = self.bridge.imgmsg_to_cv2(message, desired_encoding=desired)
        intrinsics = self._scaled_intrinsics(
            info, depth.shape[1], depth.shape[0]
        )
        return depth, intrinsics

    def _lookup_extrinsics(self, primary_info, auxiliary_info, stamp):
        if self.get_parameter('use_tf_extrinsics').value:
            auxiliary = self.tf_buffer.lookup_transform(
                primary_info.header.frame_id,
                auxiliary_info.header.frame_id,
                Time.from_msg(stamp),
                timeout=Duration(seconds=0.04),
            ).transform
            primary = self.tf_buffer.lookup_transform(
                str(self.get_parameter('base_frame').value),
                primary_info.header.frame_id,
                Time.from_msg(stamp),
                timeout=Duration(seconds=0.04),
            ).transform
            auxiliary_translation = (
                auxiliary.translation.x,
                auxiliary.translation.y,
                auxiliary.translation.z,
            )
            auxiliary_quaternion = (
                auxiliary.rotation.x,
                auxiliary.rotation.y,
                auxiliary.rotation.z,
                auxiliary.rotation.w,
            )
            primary_translation = (
                primary.translation.x,
                primary.translation.y,
                primary.translation.z,
            )
            primary_quaternion = (
                primary.rotation.x,
                primary.rotation.y,
                primary.rotation.z,
                primary.rotation.w,
            )
        else:
            auxiliary_translation = self.get_parameter(
                'auxiliary_to_primary_translation_xyz'
            ).value
            auxiliary_quaternion = self.get_parameter(
                'auxiliary_to_primary_quaternion_xyzw'
            ).value
            primary_translation = self.get_parameter(
                'primary_to_base_translation_xyz'
            ).value
            primary_quaternion = self.get_parameter(
                'primary_to_base_quaternion_xyzw'
            ).value
        return (
            quaternion_matrix_xyzw(auxiliary_quaternion),
            np.asarray(auxiliary_translation, dtype=np.float64),
            quaternion_matrix_xyzw(primary_quaternion),
            np.asarray(primary_translation, dtype=np.float64),
        )

    def _primary_callback(self, message):
        if not self.get_parameter('extrinsics_verified').value:
            self._fail('extrinsics_unverified')
            return
        with self.lock:
            primary_info = self.primary_info
            auxiliary_info = self.auxiliary_info
            auxiliary_message = self.auxiliary_message
            auxiliary_monotonic = self.auxiliary_monotonic
        if primary_info is None or auxiliary_info is None:
            self._fail('waiting_for_camera_info')
            return
        if auxiliary_message is None or auxiliary_monotonic is None:
            self._fail('waiting_for_auxiliary_image')
            return
        if time.monotonic() - auxiliary_monotonic > float(
            self.get_parameter('auxiliary_timeout_s').value
        ):
            self._fail('auxiliary_image_stale')
            return
        if (
            message.header.frame_id.lstrip('/')
            != primary_info.header.frame_id.lstrip('/')
        ):
            self._fail('primary_camera_info_frame_mismatch')
            return
        if (
            auxiliary_message.header.frame_id.lstrip('/')
            != auxiliary_info.header.frame_id.lstrip('/')
        ):
            self._fail('auxiliary_camera_info_frame_mismatch')
            return
        primary_stamp = _stamp_ns(message)
        auxiliary_stamp = _stamp_ns(auxiliary_message)
        if primary_stamp <= 0 or auxiliary_stamp <= 0:
            self._fail('invalid_sensor_stamp')
            return
        offset_s = abs(primary_stamp - auxiliary_stamp) * 1e-9
        if offset_s > float(
            self.get_parameter('maximum_sync_offset_s').value
        ):
            self._fail('sensor_time_mismatch_%.3fs' % offset_s)
            return

        try:
            primary_image, primary_intrinsics = self._prepare_bgr(
                message, primary_info
            )
            raw_mask = red_mask_bgr(
                primary_image, self._detector_config()
            )
            mask = filter_ribbon_components(
                raw_mask,
                minimum_area_fraction=float(
                    self.get_parameter(
                        'component_min_area_fraction'
                    ).value
                ),
                minimum_span_fraction=float(
                    self.get_parameter(
                        'component_min_span_fraction'
                    ).value
                ),
                minimum_aspect_ratio=float(
                    self.get_parameter(
                        'component_min_aspect_ratio'
                    ).value
                ),
            )
            if not np.any(mask):
                self._fail('no_ribbon_components')
                return
            (
                auxiliary_rotation,
                auxiliary_translation,
                primary_rotation,
                primary_translation,
            ) = self._lookup_extrinsics(
                primary_info, auxiliary_info, message.header.stamp
            )
            if self.mode == 'stereo':
                auxiliary_image, auxiliary_intrinsics = self._prepare_bgr(
                    auxiliary_message, auxiliary_info
                )
                auxiliary_mask = filter_ribbon_components(
                    red_mask_bgr(auxiliary_image, self._detector_config()),
                    minimum_area_fraction=float(self.get_parameter(
                        'component_min_area_fraction'
                    ).value),
                    minimum_span_fraction=float(self.get_parameter(
                        'component_min_span_fraction'
                    ).value),
                    minimum_aspect_ratio=float(self.get_parameter(
                        'component_min_aspect_ratio'
                    ).value),
                )
                optical_tracks, diagnostics = sparse_stereo_ribbon_tracks(
                    primary_image,
                    mask,
                    auxiliary_image,
                    auxiliary_mask,
                    primary_intrinsics,
                    auxiliary_intrinsics,
                    auxiliary_rotation,
                    auxiliary_translation,
                    sample_spacing_px=float(self.get_parameter(
                        'sample_spacing_px'
                    ).value),
                    epipolar_tolerance_px=float(self.get_parameter(
                        'epipolar_tolerance_px'
                    ).value),
                    maximum_reprojection_error_px=float(self.get_parameter(
                        'maximum_reprojection_error_px'
                    ).value),
                    minimum_range_m=float(self.get_parameter(
                        'minimum_range_m'
                    ).value),
                    maximum_range_m=float(self.get_parameter(
                        'maximum_range_m'
                    ).value),
                    minimum_ray_angle_deg=float(self.get_parameter(
                        'minimum_ray_angle_deg'
                    ).value),
                    minimum_points_per_track=int(self.get_parameter(
                        'minimum_points_per_track'
                    ).value),
                    minimum_match_fraction=float(self.get_parameter(
                        'minimum_match_fraction'
                    ).value),
                    patch_radius=int(self.get_parameter(
                        'stereo_patch_radius'
                    ).value),
                )
            else:
                depth_image, depth_intrinsics = self._prepare_depth(
                    auxiliary_message, auxiliary_info
                )
                optical_tracks, diagnostics, _ = depth_ribbon_tracks(
                    mask,
                    depth_image,
                    primary_intrinsics,
                    depth_intrinsics,
                    auxiliary_rotation,
                    auxiliary_translation,
                    depth_scale=float(self.get_parameter('depth_scale').value),
                    sample_spacing_px=float(self.get_parameter(
                        'sample_spacing_px'
                    ).value),
                    depth_sampling_stride=int(self.get_parameter(
                        'depth_sampling_stride'
                    ).value),
                    association_radius_px=int(self.get_parameter(
                        'depth_association_radius_px'
                    ).value),
                    maximum_local_depth_spread_m=float(self.get_parameter(
                        'maximum_local_depth_spread_m'
                    ).value),
                    minimum_range_m=float(self.get_parameter(
                        'minimum_range_m'
                    ).value),
                    maximum_range_m=float(self.get_parameter(
                        'maximum_range_m'
                    ).value),
                    minimum_points_per_track=int(self.get_parameter(
                        'minimum_points_per_track'
                    ).value),
                    minimum_match_fraction=float(self.get_parameter(
                        'minimum_match_fraction'
                    ).value),
                )
            base_tracks = transform_tracks(
                optical_tracks, primary_rotation, primary_translation
            )
            base_tracks = self._filter_base_tracks(base_tracks)
        except (
            CvBridgeError,
            TransformException,
            ValueError,
            TypeError,
            np.linalg.LinAlgError,
        ) as error:
            self._fail('range_error')
            self.get_logger().warning(
                'Ribbon ranging rejected frame: %s' % error,
                throttle_duration_sec=5.0,
            )
            return

        confidence_limit = float(
            self.get_parameter('minimum_range_confidence').value
        )
        if not base_tracks or diagnostics.confidence < confidence_limit:
            self._fail(
                'insufficient_%s_matches_%d_of_%d' % (
                    self.mode,
                    diagnostics.matched_pixels,
                    diagnostics.sampled_pixels,
                )
            )
            self._publish_debug(
                message, primary_image, mask, diagnostics, False
            )
            return
        self._publish_cloud(message, base_tracks)
        self.valid_publisher.publish(Bool(data=True))
        status = '%s_valid tracks=%d matches=%d/%d confidence=%.2f' % (
            self.mode,
            len(base_tracks),
            diagnostics.matched_pixels,
            diagnostics.sampled_pixels,
            diagnostics.confidence,
        )
        self.status_publisher.publish(String(data=status))
        self._publish_debug(message, primary_image, mask, diagnostics, True)

    def _filter_base_tracks(self, tracks):
        filtered = []
        minimum_points = int(
            self.get_parameter('minimum_points_per_track').value
        )
        filter_height = self.get_parameter('filter_ribbon_height').value
        expected_height = float(
            self.get_parameter('expected_ribbon_height_m').value
        )
        tolerance = float(
            self.get_parameter('ribbon_height_tolerance_m').value
        )
        maximum_range = float(self.get_parameter('maximum_range_m').value)
        for track in tracks:
            points = np.asarray(track, dtype=np.float32).reshape(-1, 3)
            keep = (
                np.isfinite(points).all(axis=1)
                & (points[:, 0] > 0.05)
                & (points[:, 0] <= maximum_range)
            )
            if filter_height:
                keep &= np.abs(points[:, 2] - expected_height) <= tolerance
            points = points[keep]
            if points.shape[0] < minimum_points:
                continue
            # Navigation consumes the road edge directly below elevated tape.
            points[:, 2] = 0.0
            filtered.append(np.ascontiguousarray(points, dtype=np.float32))
        filtered.sort(key=lambda item: item.shape[0], reverse=True)
        maximum = max(1, int(self.get_parameter('maximum_tracks').value))
        return filtered[:maximum]

    def _publish_cloud(self, source, tracks):
        points = np.vstack(tracks)
        intensity = np.concatenate([
            np.full(track.shape[0], index + 1, dtype=np.float32)
            for index, track in enumerate(tracks)
        ])
        header = Header(
            stamp=source.header.stamp,
            frame_id=str(self.get_parameter('base_frame').value),
        )
        self.cloud_publisher.publish(
            make_xyzi_cloud(header, points, intensity)
        )

    def _publish_debug(self, source, image, mask, diagnostics, valid):
        debug = image.copy()
        selected = mask > 0
        debug[selected] = (
            0.45 * debug[selected]
            + 0.55 * np.asarray((0, 0, 255), dtype=np.float32)
        ).astype(np.uint8)
        for pixel in diagnostics.primary_pixels:
            cv2.circle(
                debug,
                tuple(np.rint(pixel).astype(int)),
                3,
                (0, 255, 0) if valid else (0, 165, 255),
                -1,
                cv2.LINE_AA,
            )
        label = '%s %s  matched %d/%d  confidence %.2f' % (
            self.mode,
            'VALID' if valid else 'INVALID',
            diagnostics.matched_pixels,
            diagnostics.sampled_pixels,
            diagnostics.confidence,
        )
        cv2.rectangle(debug, (0, 0), (debug.shape[1], 38), (0, 0, 0), -1)
        cv2.putText(
            debug,
            label,
            (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.60,
            (0, 255, 0) if valid else (0, 0, 255),
            2,
            cv2.LINE_AA,
        )
        output = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
        output.header = source.header
        self.debug_publisher.publish(output)

    def _fail(self, reason):
        self.valid_publisher.publish(Bool(data=False))
        self.status_publisher.publish(String(data=reason))


def main(args=None):
    rclpy.init(args=args)
    node = RibbonMetricRanger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
