import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from fastlio_terrain_navigation.gazebo_terrain_sensor import (
    add_gaussian_noise,
    points_in_sensor_range,
)
from fastlio_terrain_navigation.terrain_simulator import (
    build_red_boundary_course_points,
)
from fastlio_terrain_navigation.terrain_mapping_core import (
    ElevationGrid,
    TerrainLimits,
    adaptive_radius_outlier_filter,
    geometry_filter,
    voxel_downsample,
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


def test_simulated_noise_is_visible_independent_and_does_not_modify_world():
    points = np.zeros((10000, 3), dtype=np.float32)
    rng = np.random.default_rng(12)

    first = add_gaussian_noise(points, 0.06, 0.015, rng)
    second = add_gaussian_noise(points, 0.06, 0.015, rng)

    assert first.dtype == np.float32
    assert np.all(points == 0.0)
    assert not np.array_equal(first, second)
    assert np.isclose(first[:, 0].std(), 0.06, atol=0.003)
    assert np.isclose(first[:, 1].std(), 0.06, atol=0.003)
    assert np.isclose(first[:, 2].std(), 0.015, atol=0.003)
    assert np.array_equal(
        first,
        add_gaussian_noise(points, 0.06, 0.015, np.random.default_rng(12)),
    )


def test_noisy_flat_scans_do_not_block_robot_footprint():
    x, y = np.meshgrid(np.arange(-5.0, -2.0, 0.1),
                       np.arange(-2.0, 1.0, 0.1))
    flat_ground = np.column_stack((
        x.ravel(), y.ravel(), np.zeros(x.size)
    )).astype(np.float32)
    grid = ElevationGrid(
        resolution=0.1, width=45, height=45,
        origin_x=-5.5, origin_y=-2.5,
        limits=TerrainLimits(min_points_per_cell=2),
    )
    rng = np.random.default_rng(12)
    for robot_x in np.linspace(-3.5, -3.26, 12):
        robot = np.array((robot_x, -0.49, 0.0))
        sensor = robot + np.array((0.0, 0.0, 0.826))
        noisy = add_gaussian_noise(flat_ground, 0.06, 0.015, rng)
        filtered = geometry_filter(
            noisy, sensor, 0.35, 12.0, -2.0, 2.5, 0.48,
            self_filter_position=robot, body_to_map_rotation=np.eye(3),
        )
        sampled = voxel_downsample(filtered, 0.08)
        denoised = adaptive_radius_outlier_filter(
            sampled, sensor, 2, 0.10, 0.015
        )
        grid.update(denoised, recompute=False)
        grid.fill_robot_footprint(
            robot_x, -0.49, 0.43 + 0.1 / np.sqrt(2),
            sample_radius=1.5, recompute=False,
        )
        grid.interpolate_small_gaps(0.4, recompute=False)
        grid.recompute_layers()

    row = int((-0.49 - grid.origin_y) / grid.resolution)
    column = int((-3.26 - grid.origin_x) / grid.resolution)
    footprint = grid.cost[row - 4:row + 5, column - 4:column + 5]
    assert np.all(footprint >= 0)
    assert np.all(footprint < 100)


def test_simulated_noise_can_be_disabled_and_rejects_negative_scale():
    points = np.array([[1.0, 2.0, 3.0]], dtype=np.float32)
    quiet = add_gaussian_noise(points, 0.0, 0.0, np.random.default_rng(0))
    assert np.array_equal(quiet, points)
    assert not np.shares_memory(quiet, points)
    with pytest.raises(ValueError):
        add_gaussian_noise(points, -0.01, 0.0, np.random.default_rng(0))


def test_red_boundary_course_cloud_contains_turn_ramp_and_no_outside_ground():
    points = build_red_boundary_course_points(0.10)
    assert np.any(
        (points[:, 0] > 5.8) & (points[:, 0] < 6.2)
        & (points[:, 1] > 3.8) & (points[:, 1] < 4.2)
    )
    ramp = points[
        (points[:, 0] > 5.8) & (points[:, 0] < 6.2)
        & (points[:, 1] > 10.9) & (points[:, 1] < 11.1)
    ]
    assert ramp.size
    assert np.median(ramp[:, 2]) == pytest.approx(0.5, abs=0.06)
    assert not np.any(
        (points[:, 0] > -6.1) & (points[:, 0] < -5.9)
        & (points[:, 1] > 1.4) & (points[:, 1] < 1.6)
    )


def test_ray_lidar_observes_ground_next_to_bounded_footprint_repair():
    package_dir = Path(__file__).resolve().parents[1]
    root = ET.parse(package_dir / 'urdf' / 'x30_gazebo.urdf.xacro').getroot()
    body = next(
        element for element in root if element.tag.endswith('x30_body')
    )
    sensor = root.find(".//sensor[@name='x30_lidar']")
    vertical = sensor.find('./ray/scan/vertical')
    sensor_pose = [float(value) for value in sensor.find('pose').text.split()]

    sensor_height = 0.646 + float(body.attrib['lidar_z']) + sensor_pose[2]
    minimum_angle = float(vertical.find('min_angle').text)
    first_ground_return = sensor_height / math.tan(abs(minimum_angle))
    noise_stddev = float(sensor.find('./ray/noise/stddev').text)

    # The mapper fills only the 0.43 m physical footprint and closes at most a
    # 0.40 m enclosed scan gap. Keep actual ground returns well inside that
    # bound so the initial free component reaches observed terrain.
    assert first_ground_return <= 0.65
    assert noise_stddev == 0.08
