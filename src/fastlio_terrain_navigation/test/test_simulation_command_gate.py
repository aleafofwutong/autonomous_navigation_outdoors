import time

from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from fastlio_terrain_navigation.simulation_command_gate import (
    SimulationCommandGate, safe_sim_command,
)


def test_simulation_command_clamps_and_rejects_nonfinite():
    command = Twist()
    command.linear.x = 2.0
    command.angular.z = -3.0
    safe = safe_sim_command(command, 0.5, 0.8)
    assert safe.linear.x == 0.5
    assert safe.angular.z == -0.8
    command.linear.x = float('nan')
    assert safe_sim_command(command, 0.5, 0.8).angular.z == 0.0


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def test_simulation_gate_stops_on_disable_timeout_and_estop():
    gate = object.__new__(SimulationCommandGate)
    gate.command_pub = FakePublisher()
    gate.enabled_pub = FakePublisher()
    gate.linear_limit = 0.5
    gate.angular_limit = 0.8
    gate.timeout_s = 0.3
    gate.enabled = False
    gate.estop_latched = False
    gate.last_command = None
    gate.last_command_time = None
    command = Twist()
    command.linear.x = 0.2
    gate._receive_command(command)
    gate._publish()
    assert gate.command_pub.messages[-1].linear.x == 0.0
    response = gate._set_enabled(SetBool.Request(data=True), SetBool.Response())
    assert response.success and gate.enabled
    gate._receive_command(command)
    gate._publish()
    assert gate.command_pub.messages[-1].linear.x == 0.2
    gate.last_command_time = time.monotonic() - 1.0
    gate._publish()
    assert gate.command_pub.messages[-1].linear.x == 0.0
    gate._receive_estop(Bool(data=True))
    assert not gate.enabled and gate.estop_latched
    response = gate._set_enabled(SetBool.Request(data=True), SetBool.Response())
    assert not response.success and not gate.enabled
    assert all(not state.data for state in gate.enabled_pub.messages[-2:])
