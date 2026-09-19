"""Body-frame LaserScan clearance for a straight M1 motion probe."""

import math


FOOTPRINT_FRONT = 0.45
CORRIDOR_HALF_WIDTH = 0.41  # 0.36 m body + 0.05 m margin.
SELF_RETURN_X = 0.55
SELF_RETURN_HALF_WIDTH = 0.12
STANDOFF_DISTANCE = 2.0
REACTION_ALLOWANCE = 0.10


def scan_clearance(scan):
    """Distance from the body front to obstacles inside its straight path."""
    if scan.header.frame_id != 'base_link' or scan.range_max < 3.0:
        return None
    nearest_x = math.inf
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance):
            continue
        if not scan.range_min <= distance <= scan.range_max:
            continue
        angle = scan.angle_min + index * scan.angle_increment
        x, y = distance * math.cos(angle), distance * math.sin(angle)
        if x < 0 or abs(y) > CORRIDOR_HALF_WIDTH:
            continue
        # Repeated stationary M1 returns at x=0.46-0.49, |y|<0.07.
        if x <= SELF_RETURN_X and abs(y) <= SELF_RETURN_HALF_WIDTH:
            continue
        nearest_x = min(nearest_x, x)
    return nearest_x - FOOTPRINT_FRONT
