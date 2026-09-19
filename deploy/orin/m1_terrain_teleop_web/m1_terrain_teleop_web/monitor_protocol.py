"""Validation for navigation control and one-way estop messages."""


DISABLED_CONTROL_TYPES = {
    'teleop_arm', 'teleop_disarm', 'key_state', 'zero', 'set_scale',
    'move', 'cmd_vel', 'start_exploration', 'stop_exploration',
}


def validate_message(message):
    """Return ``(accepted, error, action)`` for an untrusted client message."""
    if not isinstance(message, dict):
        return False, 'malformed_json', None
    kind = message.get('type')
    if kind == 'heartbeat':
        return True, '', 'heartbeat'
    if kind == 'emergency_stop':
        if message.get('latched') is not True:
            return False, 'emergency_stop_must_latch', None
        return True, '', 'emergency_stop'
    if kind == 'set_navigation':
        if type(message.get('enabled')) is not bool:
            return False, 'navigation_enabled_must_be_boolean', None
        if not message['enabled']:
            return True, '', 'stop_navigation'
        mode = message.get('mode', 'exploration')
        if mode not in ('exploration', 'point_to_point'):
            return False, 'invalid_navigation_mode', None
        return True, '', 'start_navigation_' + mode
    if kind in DISABLED_CONTROL_TYPES:
        return False, 'control_disabled', None
    return False, 'unknown_type', None
