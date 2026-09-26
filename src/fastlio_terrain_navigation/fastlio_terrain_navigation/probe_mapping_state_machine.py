"""Safe forward-probe, stop, and dual-lidar fusion state machine."""

import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import SetBool, Trigger

from .pointcloud_utils import cloud_to_xyz, make_xyzi_cloud
from .probe_mapping_core import (
    ProbeDecision,
    ProbeMappingController,
    ProbeState,
)
from .registered_cloud_bridge import transform_xyz
from .terrain_mapping_core import quaternion_rotation_matrix, voxel_downsample


class ProbeMappingStateMachine(Node):
    """Dry-run by default; publishes one fused map cloud at each 10 m stop."""

    def __init__(self):
        super().__init__('probe_mapping_state_machine')
        self.declare_parameter('enabled', False)
        self.declare_parameter('front_topic', '/front_lidar')
        self.declare_parameter('rear_topic', '/rear_lidar')
        self.declare_parameter('odometry_topic', '/odom/current_pose')
        self.declare_parameter(
            'output_cmd_vel_topic',
            '/navigation/probe_mapping/dry_run/cmd_vel',
        )
        self.declare_parameter(
            'fused_cloud_topic', '/navigation/probe_mapping/fused_cloud')
        self.declare_parameter('status_topic', '/navigation/probe_mapping/state')
        self.declare_parameter('segment_distance_m', 10.0)
        self.declare_parameter('probe_speed_mps', 0.10)
        self.declare_parameter('obstacle_stop_m', 1.50)
        self.declare_parameter('front_corridor_width_m', 0.80)
        self.declare_parameter('front_min_height_m', -0.30)
        self.declare_parameter('front_max_height_m', 1.00)
        self.declare_parameter('front_timeout_s', 0.50)
        self.declare_parameter('rear_timeout_s', 0.50)
        self.declare_parameter('rear_clock_tolerance_s', 5.0)
        self.declare_parameter('stop_duration_s', 2.0)
        self.declare_parameter('publish_rate_hz', 10.0)
        self.declare_parameter('fusion_voxel_size_m', 0.08)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('front_translation', [0.36615, 0.0, 0.0])
        self.declare_parameter(
            'front_rotation_xyzw', [0.0, 0.707106781187, 0.0,
                                    0.707106781187])
        self.declare_parameter('rear_translation', [-0.36615, 0.0, 0.0])
        self.declare_parameter('rear_rotation_xyzw', [0.0, 0.0, 0.0, 1.0])

        self.controller = ProbeMappingController(
            self.get_parameter('segment_distance_m').value,
            self.get_parameter('probe_speed_mps').value,
            self.get_parameter('obstacle_stop_m').value,
            self.get_parameter('stop_duration_s').value,
        )
        self.enabled = bool(self.get_parameter('enabled').value)
        self.front_message = None
        self.rear_message = None
        self.front_received_at = None
        self.rear_received_at = None
        self.front_distance = None
        self.pose_message = None
        self.pose_received_at = None
        self.cmd_pub = self.create_publisher(
            Twist, self.get_parameter('output_cmd_vel_topic').value, 10)
        self.fused_pub = self.create_publisher(
            PointCloud2, self.get_parameter('fused_cloud_topic').value, 2)
        self.status_pub = self.create_publisher(
            String, self.get_parameter('status_topic').value, 10)
        self.enabled_pub = self.create_publisher(
            Bool, '/navigation/probe_mapping/enabled', 1)
        self.create_subscription(
            PointCloud2, self.get_parameter('front_topic').value,
            self._front_callback, qos_profile_sensor_data)
        self.create_subscription(
            PointCloud2, self.get_parameter('rear_topic').value,
            self._rear_callback, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, self.get_parameter('odometry_topic').value,
            self._odometry_callback, 20)
        self.create_service(
            SetBool, '/navigation/probe_mapping/set_enabled',
            self._set_enabled)
        self.create_service(
            Trigger, '/navigation/probe_mapping/reset', self._reset)
        self.timer = self.create_timer(
            1.0 / float(self.get_parameter('publish_rate_hz').value),
            self._tick)
        self.enabled_pub.publish(Bool(data=self.enabled))

    def _now(self):
        return time.monotonic()

    def _front_callback(self, message):
        self.front_message = message
        self.front_received_at = self._now()
        self.front_distance = self._front_clearance(message)

    def _rear_callback(self, message):
        self.rear_message = message
        self.rear_received_at = self._now()

    def _odometry_callback(self, message):
        self.pose_message = message
        self.pose_received_at = self._now()

    def _front_clearance(self, message):
        try:
            fields = ('x', 'y', 'z')
            structured = point_cloud2.read_points(
                message, field_names=fields, skip_nans=True)
            points = np.column_stack([
                structured[field] for field in fields]).reshape(-1, 3)
        except (KeyError, TypeError, ValueError):
            return None
        if not points.size:
            return None
        half_width = float(
            self.get_parameter('front_corridor_width_m').value) / 2.0
        keep = (
            (points[:, 0] > 0.05)
            & (np.abs(points[:, 1]) <= half_width)
            & (points[:, 2] >= float(
                self.get_parameter('front_min_height_m').value))
            & (points[:, 2] <= float(
                self.get_parameter('front_max_height_m').value))
        )
        if not np.any(keep):
            return None
        return float(np.min(np.hypot(points[keep, 0], points[keep, 1])))

    def _fresh(self, received_at, timeout):
        return received_at is not None and self._now() - received_at <= timeout

    def _pose_position(self):
        if self.pose_message is None:
            return None
        p = self.pose_message.pose.pose.position
        return np.array([p.x, p.y, p.z], dtype=float)

    def _rear_clock_valid(self):
        if self.rear_message is None:
            return False
        stamp = self.rear_message.header.stamp
        stamp_s = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        now_s = self.get_clock().now().nanoseconds * 1e-9
        return stamp_s > 1_000_000_000.0 and abs(stamp_s - now_s) <= float(
            self.get_parameter('rear_clock_tolerance_s').value)

    def _set_enabled(self, request, response):
        self.enabled = bool(request.data)
        if self.enabled:
            self.controller.enable(self._pose_position())
        else:
            self.controller.disable()
            self.cmd_pub.publish(Twist())
        self.enabled_pub.publish(Bool(data=self.enabled))
        response.success = True
        response.message = self.controller.state.value
        return response

    def _reset(self, _request, response):
        self.enabled = False
        self.controller.reset()
        self.cmd_pub.publish(Twist())
        self.enabled_pub.publish(Bool(data=False))
        response.success = True
        response.message = 'probe mapping reset'
        return response

    def _transform_cloud(self, message, translation, rotation, pose):
        points = cloud_to_xyz(message)
        if points.size == 0:
            return np.empty((0, 3), dtype=np.float32)
        body = transform_xyz(points, translation, rotation)
        position, orientation = pose
        body_to_map = quaternion_rotation_matrix(np.asarray(orientation))
        return np.ascontiguousarray(
            body @ body_to_map.T + np.asarray(position, dtype=np.float32))

    def _publish_fused_cloud(self):
        if self.front_message is None or self.rear_message is None:
            return False
        if self.pose_message is None or not self._rear_clock_valid():
            return False
        pose = self._pose_position()
        orientation = self.pose_message.pose.pose.orientation
        pose_pair = (
            pose,
            [orientation.x, orientation.y, orientation.z, orientation.w],
        )
        front = self._transform_cloud(
            self.front_message,
            self.get_parameter('front_translation').value,
            self.get_parameter('front_rotation_xyzw').value,
            pose_pair,
        )
        rear = self._transform_cloud(
            self.rear_message,
            self.get_parameter('rear_translation').value,
            self.get_parameter('rear_rotation_xyzw').value,
            pose_pair,
        )
        combined = np.concatenate((front, rear), axis=0)
        combined = voxel_downsample(
            combined,
            float(self.get_parameter('fusion_voxel_size_m').value),
        )
        header = Header(
            stamp=self.pose_message.header.stamp,
            frame_id=str(self.get_parameter('map_frame').value),
        )
        self.fused_pub.publish(make_xyzi_cloud(header, combined))
        return True

    def _tick(self):
        now = self._now()
        position = self._pose_position()
        front_ready = self._fresh(
            self.front_received_at,
            float(self.get_parameter('front_timeout_s').value),
        )
        pose_ready = self._fresh(
            self.pose_received_at,
            float(self.get_parameter('front_timeout_s').value),
        )
        if not self.enabled:
            decision = ProbeDecision(ProbeState.DISABLED, reason='disabled')
        elif not pose_ready:
            self.controller.state = ProbeState.FAULT
            self.controller.last_reason = 'odometry_stale'
            decision = ProbeDecision(ProbeState.FAULT, reason='odometry_stale')
        else:
            if self.controller.state == ProbeState.WAIT_REAR_CLOCK:
                rear_ready = self._fresh(
                    self.rear_received_at,
                    float(self.get_parameter('rear_timeout_s').value),
                )
                if rear_ready and self._rear_clock_valid():
                    self.controller.resume_fusion()
            elif self.controller.state == ProbeState.WAIT_SENSOR and front_ready:
                self.controller.resume_fusion()
            decision = self.controller.step(
                now, position, front_ready, self.front_distance)
        if decision.fusion_required:
            rear_ready = self._fresh(
                self.rear_received_at,
                float(self.get_parameter('rear_timeout_s').value),
            )
            if not rear_ready:
                self.controller.fusion_blocked('rear_lidar_stale')
            elif not self._rear_clock_valid():
                self.controller.fusion_blocked('rear_clock_invalid')
            elif not self._publish_fused_cloud():
                self.controller.fusion_blocked('fusion_input_invalid')
            else:
                self.controller.fusion_complete(position)
            decision = ProbeDecision(
                self.controller.state, reason=self.controller.last_reason)
        command = Twist()
        if self.enabled and decision.state == ProbeState.PROBING:
            command.linear.x = decision.linear_x
        self.cmd_pub.publish(command)
        status = String()
        travelled = self.controller.distance(
            self.controller.start_position, position)
        status.data = (
            'state=%s cycle=%d travelled_m=%s front_clearance_m=%s '
            'rear_clock_valid=%s reason=%s' % (
                self.controller.state.value,
                self.controller.cycle,
                '%.3f' % travelled if travelled is not None else 'nan',
                '%.3f' % self.front_distance
                if self.front_distance is not None else 'nan',
                self._rear_clock_valid(),
                self.controller.last_reason,
            )
        )
        self.status_pub.publish(status)

    def destroy_node(self):
        if rclpy.ok():
            self.cmd_pub.publish(Twist())
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ProbeMappingStateMachine()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
