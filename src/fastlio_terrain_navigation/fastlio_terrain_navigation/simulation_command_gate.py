"""Fail-closed SI velocity gate for the Gazebo navigation pipeline."""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


def safe_sim_command(message, linear_limit, angular_limit):
    command = Twist()
    if not all(math.isfinite(value) for value in (
            message.linear.x, message.angular.z)):
        return command
    command.linear.x = max(-linear_limit, min(linear_limit, message.linear.x))
    command.angular.z = max(-angular_limit, min(angular_limit, message.angular.z))
    return command


class SimulationCommandGate(Node):
    def __init__(self):
        super().__init__('simulation_command_gate')
        self.declare_parameter('input_topic', '/navigation/sim/dry_run/cmd_vel')
        self.declare_parameter('output_topic', '/cmd_vel')
        self.declare_parameter('estop_topic', '/simulation/safety/soft_estop_cmd')
        self.declare_parameter('input_timeout_s', 0.30)
        self.declare_parameter('max_linear_mps', 0.5)
        self.declare_parameter('max_angular_radps', 0.8)
        self.timeout_s = float(self.get_parameter('input_timeout_s').value)
        self.linear_limit = float(self.get_parameter('max_linear_mps').value)
        self.angular_limit = float(self.get_parameter('max_angular_radps').value)
        if any(not math.isfinite(value) or value <= 0 for value in (
                self.timeout_s, self.linear_limit, self.angular_limit)):
            raise ValueError('simulation command gate limits must be positive')
        self.enabled = False
        self.estop_latched = False
        self.last_command = None
        self.last_command_time = None
        status_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.command_pub = self.create_publisher(
            Twist, self.get_parameter('output_topic').value, 10)
        self.enabled_pub = self.create_publisher(
            Bool, '/navigation/command_gate/enabled', status_qos)
        self.create_subscription(
            Twist, self.get_parameter('input_topic').value,
            self._receive_command, 10)
        self.create_subscription(
            Bool, self.get_parameter('estop_topic').value,
            self._receive_estop, status_qos)
        self.create_service(
            SetBool, '/navigation/command_gate/set_enabled', self._set_enabled)
        self.create_timer(0.05, self._publish)
        self.enabled_pub.publish(Bool(data=False))
        self.command_pub.publish(Twist())

    def _receive_command(self, message):
        self.last_command = safe_sim_command(
            message, self.linear_limit, self.angular_limit)
        self.last_command_time = time.monotonic()

    def _receive_estop(self, message):
        if message.data:
            self.estop_latched = True
            self.enabled = False
            self.last_command = None
            self.enabled_pub.publish(Bool(data=False))
            self.command_pub.publish(Twist())

    def _set_enabled(self, request, response):
        self.enabled = bool(request.data) and not self.estop_latched
        self.last_command = None
        self.last_command_time = None
        self.enabled_pub.publish(Bool(data=self.enabled))
        self.command_pub.publish(Twist())
        response.success = not (request.data and self.estop_latched)
        response.message = ('estop_latched' if not response.success else
                            'enabled' if self.enabled else 'disabled')
        return response

    def _publish(self):
        fresh = (self.last_command_time is not None and
                 time.monotonic() - self.last_command_time <= self.timeout_s)
        self.command_pub.publish(
            self.last_command if self.enabled and not self.estop_latched
            and fresh else Twist())


def main(args=None):
    rclpy.init(args=args)
    node = SimulationCommandGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.command_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
