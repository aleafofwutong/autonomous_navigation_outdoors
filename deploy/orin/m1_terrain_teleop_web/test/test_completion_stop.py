"""Completion must close the guarded real-robot navigation chain."""

import threading

from std_msgs.msg import Bool

from m1_terrain_teleop_web.ros_bridge import MonitorBridge


class CompletionBridge:
    _receive_exploration_complete = (
        MonitorBridge._receive_exploration_complete)

    def __init__(self, requested=True, mode='exploration'):
        self.lock = threading.RLock()
        self.exploration_complete = False
        self.exploration_received = None
        self.navigation_requested = requested
        self.navigation_mode = mode
        self.stop_requests = []

    def request_navigation(self, enabled, **kwargs):
        self.stop_requests.append((enabled, kwargs))


def test_completed_exploration_requests_guarded_stop():
    bridge = CompletionBridge()

    bridge._receive_exploration_complete(Bool(data=True))

    assert bridge.exploration_complete is True
    assert bridge.stop_requests == [(
        False, {'stop_reason': 'exploration complete'})]


def test_completion_does_not_interrupt_point_to_point_or_stopped_mode():
    for bridge in (
            CompletionBridge(mode='point_to_point'),
            CompletionBridge(requested=False)):
        bridge._receive_exploration_complete(Bool(data=True))
        assert bridge.stop_requests == []
