import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from fastlio_terrain_navigation.gazebo_terrain_sensor import (
    points_in_sensor_range,
)


def test_points_in_sensor_range_does_not_reveal_distant_terrain():
    points = np.array([
        [0.0, 0.0, 0.0],
        [3.0, 4.0, 0.2],
        [5.01, 0.0, 0.0],
        [-8.0, 1.0, 1.0],
    ])

    visible = points_in_sensor_range(points, 0.0, 0.0, 5.0)

    assert np.allclose(visible, points[:2])


def test_ray_lidar_observes_ground_next_to_bounded_footprint_repair():
    package_dir = Path(__file__).resolve().parents[1]
    root = ET.parse(package_dir / 'urdf' / 'x30_gazebo.urdf.xacro').getroot()
    body = next(element for element in root if element.tag.endswith('x30_body'))
    sensor = root.find(".//sensor[@name='x30_lidar']")
    vertical = sensor.find('./ray/scan/vertical')
    sensor_pose = [float(value) for value in sensor.find('pose').text.split()]

    sensor_height = 0.646 + float(body.attrib['lidar_z']) + sensor_pose[2]
    minimum_angle = float(vertical.find('min_angle').text)
    first_ground_return = sensor_height / math.tan(abs(minimum_angle))

    # The mapper fills only the 0.43 m physical footprint and closes at most a
    # 0.40 m enclosed scan gap. Keep actual ground returns well inside that
    # bound so the initial free component reaches observed terrain.
    assert first_ground_return <= 0.65
