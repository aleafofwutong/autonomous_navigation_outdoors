"""Drive the kinematic Gazebo quadruped from planar velocity commands."""

import math
import time

import numpy as np
import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .geometry import quaternion_from_euler
from .terrain_simulator import terrain_height


def request_has_timed_out(future, started_at, now, timeout_s):
    """Return whether an unresolved Gazebo service request is stale."""
    return (
        future is not None
        and not future.done()
        and started_at is not None
        and now - started_at > timeout_s
    )


def red_boundary_course_height(x, y):
    """Height of the straight ramp and platform in the ribbon course."""
    in_course = abs(float(x) - 6.0) <= 1.5 and float(y) >= 9.0
    if not in_course:
        return 0.0
    return float(np.clip((float(y) - 9.0) / 4.0, 0.0, 1.0))


def terrain_pose(x, y, yaw, sample=0.08, height_function=terrain_height):
    """Return terrain-following z and orientation for a planar command pose."""
    z = float(height_function(x, y))
    dz_dx = float(
        height_function(x + sample, y) - height_function(x - sample, y)
    ) / (2.0 * sample)
    dz_dy = float(
        height_function(x, y + sample) - height_function(x, y - sample)
    ) / (2.0 * sample)
    forward = dz_dx * math.cos(yaw) + dz_dy * math.sin(yaw)
    lateral = -dz_dx * math.sin(yaw) + dz_dy * math.cos(yaw)
    max_tilt = math.radians(35.0)
    roll = float(np.clip(math.atan(lateral), -max_tilt, max_tilt))
    pitch = float(np.clip(-math.atan(forward), -max_tilt, max_tilt))
    return z, quaternion_from_euler(roll, pitch, yaw)


class GazeboMotionBridge(Node):
    def __init__(self):
        super().__init__('gazebo_motion_bridge')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter(
            'set_entity_state_service', '/gazebo/set_entity_state'
        )
        self.declare_parameter('entity_name', 'x30')
        self.declare_parameter('initial_x', -6.0)
        self.declare_parameter('initial_y', 0.0)
        self.declare_parameter('initial_yaw', 0.0)
        self.declare_parameter('flat_terrain', False)
        self.declare_parameter('terrain_profile', 'demo')
        self.declare_parameter('max_linear_speed', 0.8)
        self.declare_parameter('max_angular_speed', 1.2)
        self.declare_parameter('command_timeout_s', 0.5)
        self.declare_parameter('service_request_timeout_s', 0.5)

        self.entity_name = str(self.get_parameter('entity_name').value)
        self.x = float(self.get_parameter('initial_x').value)
        self.y = float(self.get_parameter('initial_y').value)
        self.yaw = float(self.get_parameter('initial_yaw').value)
        self.linear = 0.0
        self.angular = 0.0
        self.last_update = None
        self.last_command = None
        self.pending_request = None
        self.pending_request_started = None
        self.last_request_warning = -math.inf
        self.client = self.create_client(
            SetEntityState,
            str(self.get_parameter('set_entity_state_service').value),
        )
        self.create_subscription(
            Twist,
            str(self.get_parameter('cmd_vel_topic').value),
            self._cmd_vel_callback,
            10,
        )
        self.create_timer(0.02, self._update)

    def _cmd_vel_callback(self, message):
        max_linear = float(self.get_parameter('max_linear_speed').value)
        max_angular = float(self.get_parameter('max_angular_speed').value)
        self.linear = float(
            np.clip(message.linear.x, -max_linear, max_linear)
        )
        self.angular = float(
            np.clip(message.angular.z, -max_angular, max_angular)
        )
        self.last_command = self.get_clock().now()

    def _update(self):
        now = self.get_clock().now()
        if self.last_update is None:
            self.last_update = now
            return
        dt = min(
            max((now - self.last_update).nanoseconds * 1e-9, 0.0), 0.1
        )
        self.last_update = now
        command_timeout = float(
            self.get_parameter('command_timeout_s').value
        )
        if (
            self.last_command is None
            or (now - self.last_command).nanoseconds * 1e-9 > command_timeout
        ):
            linear = 0.0
            angular = 0.0
        else:
            linear = self.linear
            angular = self.angular

        self.x += linear * math.cos(self.yaw) * dt
        self.y += linear * math.sin(self.yaw) * dt
        self.yaw = math.atan2(
            math.sin(self.yaw + angular * dt),
            math.cos(self.yaw + angular * dt),
        )
        if not self.client.service_is_ready():
            return
        if self.pending_request is not None:
            monotonic_now = time.monotonic()
            request_timeout = float(
                self.get_parameter('service_request_timeout_s').value
            )
            if request_has_timed_out(
                self.pending_request,
                self.pending_request_started,
                monotonic_now,
                request_timeout,
            ):
                self.pending_request.cancel()
                self.pending_request = None
                self.pending_request_started = None
                if monotonic_now - self.last_request_warning >= 5.0:
                    self.get_logger().warning(
                        'Gazebo pose update timed out; retrying latest pose'
                    )
                    self.last_request_warning = monotonic_now
            elif not self.pending_request.done():
                return
            else:
                self.pending_request = None
                self.pending_request_started = None
        self._set_pose(linear, angular)

    def _set_pose(self, linear, angular):
        if self.get_parameter('flat_terrain').value:
            z = 0.0
            quaternion = quaternion_from_euler(0.0, 0.0, self.yaw)
        else:
            profile = str(self.get_parameter('terrain_profile').value)
            height_function = (
                red_boundary_course_height
                if profile == 'red_boundary_course'
                else terrain_height
            )
            z, quaternion = terrain_pose(
                self.x, self.y, self.yaw,
                height_function=height_function,
            )
        state = EntityState()
        state.name = self.entity_name
        state.reference_frame = 'world'
        state.pose.position.x = self.x
        state.pose.position.y = self.y
        state.pose.position.z = z
        state.pose.orientation.x = quaternion[0]
        state.pose.orientation.y = quaternion[1]
        state.pose.orientation.z = quaternion[2]
        state.pose.orientation.w = quaternion[3]
        state.twist.linear.x = linear * math.cos(self.yaw)
        state.twist.linear.y = linear * math.sin(self.yaw)
        state.twist.angular.z = angular
        request = SetEntityState.Request(state=state)
        self.pending_request = self.client.call_async(request)
        self.pending_request_started = time.monotonic()


def main(args=None):
    rclpy.init(args=args)
    node = GazeboMotionBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
