"""Protocol and HTTP boundary tests for the status-and-estop monitor."""

import json
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from m1_terrain_teleop_web.monitor_protocol import validate_message
from m1_terrain_teleop_web.web_server import create_app


class FakeBridge:
    def __init__(self):
        self.clients = set()
        self.estop_count = 0
        self.navigation_requests = []

    def snapshot(self, _client_id):
        return {
            'monitor': {
                'server_time': 100.0,
                'client_count': len(self.clients),
                'mode': 'DISPLAY_NAVIGATION_ESTOP',
            },
            'strategy': {'available': False, 'state': None,
                         'reason': 'STRATEGY_STATE_NEVER_RECEIVED'},
            'exploration': {'available': False, 'state': None,
                            'reason': 'EXPLORATION_STATE_NEVER_RECEIVED'},
            'terrain_map': {'available': False, 'state': None,
                            'reason': 'TERRAIN_MAP_NEVER_RECEIVED'},
            'safety': {
                'emergency_stop_requested': self.estop_count > 0,
                'publisher_subscribers': 2,
                'remote_recovery_allowed': False,
            },
            'navigation_control': {
                'requested': False,
                'mode': 'manual_mapping',
                'state': 'STOPPED',
                'result': 'ready',
                'command_gate_enabled': False,
                'services_ready': True,
            },
        }

    def handle_message(self, _client_id, message):
        accepted, error, action = validate_message(message)
        if accepted and action == 'emergency_stop':
            self.estop_count += 1
        elif accepted and action.startswith('start_navigation_'):
            self.navigation_requests.append((True, action.removeprefix(
                'start_navigation_')))
        elif accepted and action == 'stop_navigation':
            self.navigation_requests.append((False, None))
        return accepted, error

    def client_connected(self, client_id):
        self.clients.add(client_id)

    def client_disconnected(self, client_id):
        self.clients.discard(client_id)


@pytest.fixture
def app_client():
    bridge = FakeBridge()
    app = create_app(bridge, Path(__file__).parents[1] / 'static')
    return TestClient(app), bridge


def test_protocol_accepts_navigation_heartbeat_and_latched_estop():
    assert validate_message({'type': 'heartbeat'}) == (True, '', 'heartbeat')
    assert validate_message({'type': 'emergency_stop', 'latched': True}) == (
        True, '', 'emergency_stop')
    assert validate_message({'type': 'emergency_stop', 'latched': False}) == (
        False, 'emergency_stop_must_latch', None)
    assert validate_message({
        'type': 'set_navigation', 'enabled': True,
    }) == (True, '', 'start_navigation_exploration')
    assert validate_message({
        'type': 'set_navigation', 'enabled': True,
        'mode': 'point_to_point',
    }) == (True, '', 'start_navigation_point_to_point')
    assert validate_message({
        'type': 'set_navigation', 'enabled': False,
    }) == (True, '', 'stop_navigation')
    assert validate_message({
        'type': 'set_navigation', 'enabled': 1,
    }) == (False, 'navigation_enabled_must_be_boolean', None)
    assert validate_message({
        'type': 'set_navigation', 'enabled': True, 'mode': 'invalid',
    }) == (False, 'invalid_navigation_mode', None)


@pytest.mark.parametrize('kind', [
    'teleop_arm', 'teleop_disarm', 'key_state', 'zero', 'set_scale',
    'move', 'cmd_vel', 'start_exploration', 'stop_exploration',
])
def test_protocol_rejects_motion_and_recovery_controls(kind):
    assert validate_message({'type': kind}) == (
        False, 'control_disabled', None)


def test_protocol_rejects_malformed_and_unknown_messages():
    for message in (None, 1, [], 'bad'):
        assert validate_message(message)[0] is False
    assert validate_message({}) == (False, 'unknown_type', None)
    assert validate_message({'type': 'emergency_stop'})[0] is False
    assert validate_message({'type': 'recover_estop'})[0] is False


def test_http_is_read_only_and_exposes_monitor_health(app_client):
    client, _ = app_client
    for endpoint in ('/', '/app.js', '/style.css', '/api/status', '/api/health'):
        assert client.get(endpoint).status_code == 200
    health = client.get('/api/health').json()
    assert health['mode'] == 'DISPLAY_NAVIGATION_ESTOP'
    assert health['motion_control_available'] is False
    assert health['autonomous_navigation_control_available'] is True
    for verb in ('post', 'put', 'patch', 'delete'):
        assert getattr(client, verb)('/api/status').status_code == 405


def test_status_websocket_rejects_motion_and_acknowledges_estop(app_client):
    client, bridge = app_client
    with client.websocket_connect('/ws/status') as ws:
        ws.send_json({'type': 'cmd_vel', 'linear': 1.0})
        response = {}
        for _ in range(10):
            response = ws.receive_json()
            if response.get('type') == 'error':
                break
        assert response == {'type': 'error', 'error': 'control_disabled'}

        ws.send_json({'type': 'emergency_stop', 'latched': True})
        response = {}
        for _ in range(10):
            response = ws.receive_json()
            if response.get('type') == 'emergency_stop_ack':
                break
        assert response == {'type': 'emergency_stop_ack', 'accepted': True}
    assert bridge.estop_count == 1


def test_status_websocket_controls_only_guarded_navigation(app_client):
    client, bridge = app_client
    with client.websocket_connect('/ws/status') as ws:
        ws.send_json({
            'type': 'set_navigation', 'enabled': True,
            'mode': 'point_to_point',
        })
        response = {}
        for _ in range(10):
            response = ws.receive_json()
            if response.get('type') == 'navigation_ack':
                break
        assert response == {
            'type': 'navigation_ack', 'accepted': True, 'enabled': True,
            'mode': 'point_to_point',
        }
    assert bridge.navigation_requests == [(True, 'point_to_point')]


def test_snapshot_is_json_serializable(app_client):
    _, bridge = app_client
    json.dumps(bridge.snapshot('client'), allow_nan=False)


def test_frontend_has_only_navigation_and_estop_controls():
    static = Path(__file__).parents[1] / 'static'
    html = (static / 'index.html').read_text()
    javascript = (static / 'app.js').read_text()
    assert 'id="btn-estop"' in html
    assert 'id="btn-navigation-start"' in html
    assert 'id="btn-p2p-start"' in html
    assert 'id="btn-navigation-stop"' in html
    assert '急停' in html
    for forbidden in ('↑ 前进', '↓ 后退', '← 左移', '→ 右移',
                      '启用键盘控制', '恢复急停', 'btn-arm', 'btn-scale',
                      'data-key='):
        assert forbidden not in html
    for forbidden in ('keydown', 'keyup', 'teleop_arm', 'key_state',
                      'set_scale', 'recover_estop'):
        assert forbidden not in javascript
    assert 'set_navigation' in javascript
    assert 'point_to_point' in javascript


def test_runtime_source_has_no_velocity_publisher():
    package = Path(__file__).parents[1] / 'm1_terrain_teleop_web'
    source = '\n'.join(path.read_text() for path in package.glob('*.py'))
    assert 'geometry_msgs' not in source
    assert 'cmd_move_norm' not in source
    assert "Bool, c['ros.soft_estop_topic']" in source
