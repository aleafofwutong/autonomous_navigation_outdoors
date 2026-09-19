import math

from geometry_msgs.msg import Twist

from fastlio_terrain_navigation.navigation_command_gate import (
    normalize_navigation_command,
)


def test_navigation_command_is_normalized_and_clamped():
    command = Twist()
    command.linear.x = 0.10
    command.linear.y = -0.30
    command.angular.z = 0.30

    result = normalize_navigation_command(
        command, (0.20, 0.20, 0.60), (0.75, 0.75, 0.75))

    assert result.linear.x == 0.5
    assert result.linear.y == -0.75
    assert result.angular.z == 0.5


def test_non_finite_navigation_command_fails_closed():
    command = Twist()
    command.linear.x = math.nan
    command.linear.y = math.inf
    command.angular.z = -math.inf

    result = normalize_navigation_command(
        command, (0.20, 0.20, 0.60), (0.75, 0.75, 0.75))

    assert result.linear.x == 0.0
    assert result.linear.y == 0.0
    assert result.angular.z == 0.0
