"""Fail-closed adapter from Nav2 SI velocities to the M1 normalized input."""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


def _normalized(value, reference, output_limit):
    if (
        not math.isfinite(value)
        or not math.isfinite(reference)
        or reference <= 0.0
        or not math.isfinite(output_limit)
        or not 0.0 < output_limit <= 1.0
    ):
        return 0.0
    return max(-output_limit, min(output_limit, value / reference))


def normalize_navigation_command(message, references, output_limits):
    """Convert Nav2 SI units to the strategy switcher's normalized intent."""
    output = Twist()
    output.linear.x = _normalized(
        float(message.linear.x), references[0], output_limits[0])
    output.linear.y = _normalized(
        float(message.linear.y), references[1], output_limits[1])
    output.angular.z = _normalized(
        float(message.angular.z), references[2], output_limits[2])
    return output


class NavigationCommandGate(Node):
    def __init__(self):
        super().__init__('navigation_command_gate')
        self.declare_parameter(
            'input_topic', '/navigation/dry_run/cmd_vel')
        self.declare_parameter(
            'output_topic', '/terrain_strategy/cmd_move_norm')
        self.declare_parameter('enabled', False)
        self.declare_parameter('input_timeout_s', 0.30)
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('linear_reference_mps', 0.65)
        self.declare_parameter('lateral_reference_mps', 0.20)
        self.declare_parameter('yaw_reference_radps', 1.20)
        self.declare_parameter('max_linear_normalized', 0.25)
        self.declare_parameter('max_lateral_normalized', 0.25)
        self.declare_parameter('max_yaw_normalized', 0.35)

        self.enabled = bool(self.get_parameter('enabled').value)
        self.last_command = None
        self.last_command_time = None
        self.timeout_s = float(self.get_parameter('input_timeout_s').value)
        rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.references = (
            float(self.get_parameter('linear_reference_mps').value),
            float(self.get_parameter('lateral_reference_mps').value),
            float(self.get_parameter('yaw_reference_radps').value),
        )
        self.output_limits = (
            float(self.get_parameter('max_linear_normalized').value),
            float(self.get_parameter('max_lateral_normalized').value),
            float(self.get_parameter('max_yaw_normalized').value),
        )
        if self.timeout_s <= 0.0 or rate_hz <= 0.0 or any(
                not math.isfinite(value) or value <= 0.0
                for value in self.references) or any(
                    not math.isfinite(value) or not 0.0 < value <= 1.0
                    for value in self.output_limits):
            raise ValueError('navigation command gate limits must be positive')

        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.command_pub = self.create_publisher(
            Twist, str(self.get_parameter('output_topic').value), 10)
        self.enabled_pub = self.create_publisher(
            Bool, '/navigation/command_gate/enabled', status_qos)
        self.create_subscription(
            Twist,
            str(self.get_parameter('input_topic').value),
            self._receive_command,
            10,
        )
        self.create_service(
            SetBool,
            '/navigation/command_gate/set_enabled',
            self._set_enabled,
        )
        self.create_timer(1.0 / rate_hz, self._publish)
        self.enabled_pub.publish(Bool(data=self.enabled))
        self.command_pub.publish(Twist())

    def _receive_command(self, message):
        self.last_command = normalize_navigation_command(
            message, self.references, self.output_limits)
        self.last_command_time = time.monotonic()

    def _set_enabled(self, request, response):
        self.enabled = bool(request.data)
        if not self.enabled:
            self.last_command = None
            self.last_command_time = None
            self.command_pub.publish(Twist())
        self.enabled_pub.publish(Bool(data=self.enabled))
        response.success = True
        response.message = 'enabled' if self.enabled else 'disabled'
        return response

    def _publish(self):
        command = Twist()
        if (
            self.enabled
            and self.last_command is not None
            and self.last_command_time is not None
            and time.monotonic() - self.last_command_time <= self.timeout_s
        ):
            command = self.last_command
        self.command_pub.publish(command)


def main(args=None):
    rclpy.init(args=args)
    node = NavigationCommandGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.command_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
