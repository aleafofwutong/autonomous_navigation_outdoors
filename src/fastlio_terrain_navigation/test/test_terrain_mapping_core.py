import math

import numpy as np

from fastlio_terrain_navigation.terrain_mapping_core import (
    ElevationGrid,
    LETHAL_COST,
    TerrainLimits,
    adaptive_radius_outlier_filter,
    geometry_filter,
    quaternion_rotation_matrix,
    voxel_downsample,
)


def make_grid(size=11, resolution=0.1):
    return ElevationGrid(
        resolution=resolution,
        width=size,
        height=size,
        origin_x=0.0,
        origin_y=0.0,
        limits=TerrainLimits(),
    )


def set_surface(grid, elevation):
    grid.elevation[:] = elevation
    grid.minimum[:] = elevation
    grid.maximum[:] = elevation
    grid.point_count[:] = 1
    grid.recompute_layers()


def test_flat_surface_is_known_and_traversable():
    grid = make_grid()
    set_surface(grid, np.zeros((11, 11), dtype=np.float32))

    assert grid.slope[5, 5] == 0.0
    assert grid.roughness[5, 5] == 0.0
    assert 0 <= grid.cost[5, 5] < LETHAL_COST


def test_30_degree_plane_is_traversable():
    grid = make_grid()
    _rows, columns = np.indices((11, 11))
    elevation = columns * grid.resolution * math.tan(math.radians(30.0))
    set_surface(grid, elevation.astype(np.float32))

    assert np.isclose(grid.slope[5, 5], 30.0, atol=0.2)
    assert grid.cost[5, 5] < LETHAL_COST


def test_40_degree_plane_is_lethal():
    grid = make_grid()
    _rows, columns = np.indices((11, 11))
    elevation = columns * grid.resolution * math.tan(math.radians(40.0))
    set_surface(grid, elevation.astype(np.float32))

    assert np.isclose(grid.slope[5, 5], 40.0, atol=0.2)
    assert grid.cost[5, 5] == LETHAL_COST


def test_noisy_18_degree_plane_is_not_fragmented_into_lethal_cells():
    grid = make_grid(size=25)
    rows, columns = np.indices((25, 25))
    elevation = (
        columns * grid.resolution * math.tan(math.radians(18.0))
        + np.where((rows + columns) % 2, 0.02, -0.02)
    )

    set_surface(grid, elevation.astype(np.float32))

    interior = np.s_[3:-3, 3:-3]
    assert np.nanmax(grid.slope[interior]) < 35.0
    assert np.all(grid.cost[interior] < LETHAL_COST)


def test_noisy_42_degree_plane_remains_lethal():
    grid = make_grid(size=25)
    rows, columns = np.indices((25, 25))
    elevation = (
        columns * grid.resolution * math.tan(math.radians(42.0))
        + np.where((rows + columns) % 2, 0.01, -0.01)
    )

    set_surface(grid, elevation.astype(np.float32))

    interior = np.s_[3:-3, 3:-3]
    assert np.nanmin(grid.slope[interior]) > 35.0
    assert np.all(grid.cost[interior] == LETHAL_COST)


def test_30_cm_step_is_not_misclassified_as_steep_slope():
    grid = make_grid()
    elevation = np.zeros((11, 11), dtype=np.float32)
    elevation[:, 6:] = 0.30
    set_surface(grid, elevation)

    assert grid.step[5, 5] == np.float32(0.30)
    assert grid.slope[5, 5] == 0.0
    assert grid.cost[5, 5] < LETHAL_COST


def test_40_cm_step_is_a_cliff_and_lethal():
    grid = make_grid()
    elevation = np.zeros((11, 11), dtype=np.float32)
    elevation[:, 6:] = 0.40
    set_surface(grid, elevation)

    assert grid.cliff[5, 5]
    assert grid.cost[5, 5] == LETHAL_COST


def test_vertical_span_detects_overhang():
    grid = make_grid()
    set_surface(grid, np.zeros((11, 11), dtype=np.float32))
    grid.maximum[5, 5] = 0.60
    grid.overhang_evidence[5, 5] = grid.limits.overhang_evidence_threshold
    grid.recompute_layers()

    assert grid.overhang[5, 5]
    assert grid.cost[5, 5] == LETHAL_COST


def test_vertical_span_without_temporal_evidence_is_not_an_overhang():
    grid = make_grid()
    set_surface(grid, np.zeros((11, 11), dtype=np.float32))
    grid.maximum[5, 5] = 0.60
    grid.recompute_layers()

    assert not grid.overhang[5, 5]
    assert grid.cost[5, 5] < LETHAL_COST


def test_overhang_requires_repeated_scan_evidence_and_then_clears():
    grid = ElevationGrid(
        resolution=0.1,
        width=11,
        height=11,
        origin_x=0.0,
        origin_y=0.0,
        limits=TerrainLimits(
            overhang_min_span=0.45,
            overhang_evidence_threshold=4,
            overhang_hit_increment=3,
            overhang_decay_per_cloud=1,
            overhang_evidence_max=10,
        ),
    )
    vertical = np.array([
        [0.55, 0.55, 0.0],
        [0.55, 0.55, 0.60],
    ], dtype=np.float32)
    ground = np.array([[0.55, 0.55, 0.0]], dtype=np.float32)

    grid.update(vertical)
    assert not grid.overhang[5, 5]

    grid.update(vertical)
    assert grid.overhang[5, 5]
    assert grid.cost[5, 5] == LETHAL_COST

    grid.update(ground)
    assert grid.overhang[5, 5]
    grid.update(ground)
    assert not grid.overhang[5, 5]


def test_stale_overhang_evidence_decays_when_other_cells_are_observed():
    grid = ElevationGrid(
        resolution=0.1,
        width=11,
        height=11,
        origin_x=0.0,
        origin_y=0.0,
        limits=TerrainLimits(
            overhang_evidence_threshold=4,
            overhang_hit_increment=3,
            overhang_decay_per_cloud=1,
            overhang_evidence_max=10,
        ),
    )
    vertical = np.array([
        [0.55, 0.55, 0.0],
        [0.55, 0.55, 0.60],
    ], dtype=np.float32)
    other_ground = np.array([[0.15, 0.15, 0.0]], dtype=np.float32)
    grid.update(vertical)
    grid.update(vertical)
    assert grid.overhang[5, 5]

    grid.update(other_ground)
    grid.update(other_ground)

    assert not grid.overhang[5, 5]


def test_enclosed_unknown_cell_is_negative_obstacle():
    grid = make_grid()
    set_surface(grid, np.zeros((11, 11), dtype=np.float32))
    grid.point_count[5, 5] = 0
    grid.elevation[5, 5] = np.nan
    grid.recompute_layers()

    assert grid.cliff[5, 5]
    assert grid.cost[5, 5] == LETHAL_COST


def test_unknown_map_edge_is_not_assumed_to_be_a_cliff():
    grid = make_grid()
    grid.elevation[4:7, 4:7] = 0.0
    grid.minimum[4:7, 4:7] = 0.0
    grid.maximum[4:7, 4:7] = 0.0
    grid.point_count[4:7, 4:7] = 1
    grid.recompute_layers()

    assert not grid.cliff[4, 3]
    assert grid.cost[4, 3] == -1


def test_robot_self_filter_hole_is_filled_from_ground_annulus():
    grid = make_grid()
    elevation = np.zeros((11, 11), dtype=np.float32)
    grid.elevation[:] = elevation
    grid.minimum[:] = elevation
    grid.maximum[:] = elevation
    grid.point_count[:] = 1
    rows, columns = grid.world_to_cell(0.55, 0.55)
    grid.elevation[rows, columns] = np.nan
    grid.minimum[rows, columns] = np.inf
    grid.maximum[rows, columns] = -np.inf
    grid.point_count[rows, columns] = 0
    grid.recompute_layers()

    changed = grid.fill_robot_footprint(0.55, 0.55, 0.2)

    assert changed > 0
    row, column = grid.world_to_cell(0.55, 0.55)
    assert grid.known[row, column]
    assert grid.cost[row, column] < LETHAL_COST


def test_robot_footprint_preserves_real_overhang_span():
    grid = make_grid()
    set_surface(grid, np.zeros((11, 11), dtype=np.float32))
    row, column = grid.world_to_cell(0.55, 0.55)
    grid.maximum[row, column] = 0.70
    grid.overhang_evidence[row, column] = grid.limits.overhang_evidence_threshold
    grid.recompute_layers()
    assert grid.overhang[row, column]

    changed = grid.fill_robot_footprint(0.55, 0.55, 0.20)

    assert changed == 0
    assert grid.overhang[row, column]
    assert grid.cost[row, column] == LETHAL_COST


def test_robot_footprint_softens_only_slight_slope_threshold_noise():
    grid = make_grid()
    set_surface(grid, np.zeros((11, 11), dtype=np.float32))
    row, column = grid.world_to_cell(0.55, 0.55)
    grid.slope[row, column] = 37.2
    grid.roughness[row, column] = 0.03
    grid.step[row, column] = 0.10
    grid.cost[row, column] = LETHAL_COST

    changed = grid.allow_robot_footprint_slope_escape(
        0.55, 0.55, 0.43, 3.0
    )

    assert changed == 1
    assert 0 <= grid.cost[row, column] < LETHAL_COST


def test_robot_footprint_escape_keeps_geometric_hazards_lethal():
    cases = ('steep_slope', 'roughness', 'step', 'cliff', 'overhang')
    for hazard in cases:
        grid = make_grid()
        set_surface(grid, np.zeros((11, 11), dtype=np.float32))
        row, column = grid.world_to_cell(0.55, 0.55)
        grid.slope[row, column] = 37.2
        grid.roughness[row, column] = 0.03
        grid.step[row, column] = 0.10
        if hazard == 'steep_slope':
            grid.slope[row, column] = 40.0
        elif hazard == 'roughness':
            grid.roughness[row, column] = 0.09
        elif hazard == 'step':
            grid.step[row, column] = 0.36
        elif hazard == 'cliff':
            grid.cliff[row, column] = True
        elif hazard == 'overhang':
            grid.overhang[row, column] = True
        grid.cost[row, column] = LETHAL_COST

        changed = grid.allow_robot_footprint_slope_escape(
            0.55, 0.55, 0.43, 3.0
        )

        assert changed == 0, hazard
        assert grid.cost[row, column] == LETHAL_COST, hazard


def test_robot_footprint_escape_does_not_clear_outside_current_footprint():
    grid = make_grid()
    set_surface(grid, np.zeros((11, 11), dtype=np.float32))
    row, column = grid.world_to_cell(0.95, 0.55)
    grid.slope[row, column] = 37.2
    grid.roughness[row, column] = 0.03
    grid.step[row, column] = 0.10
    grid.cost[row, column] = LETHAL_COST

    changed = grid.allow_robot_footprint_slope_escape(
        0.55, 0.55, 0.30, 3.0
    )

    assert changed == 0
    assert grid.cost[row, column] == LETHAL_COST


def test_oriented_footprint_escape_covers_padded_rectangle_corner():
    grid = make_grid(size=31)
    set_surface(grid, np.zeros((31, 31), dtype=np.float32))
    row, column = grid.world_to_cell(1.85, 1.75)
    grid.slope[row, column] = 37.2
    grid.roughness[row, column] = 0.03
    grid.step[row, column] = 0.10
    grid.cost[row, column] = LETHAL_COST

    changed = grid.allow_robot_footprint_slope_escape_box(
        1.55,
        1.55,
        0.0,
        half_length=0.34,
        half_width=0.30,
        slope_margin_deg=3.0,
    )

    assert changed == 1
    assert grid.cost[row, column] < LETHAL_COST


def test_oriented_footprint_escape_rotates_with_robot_yaw():
    grid = make_grid(size=31)
    set_surface(grid, np.zeros((31, 31), dtype=np.float32))
    inside_row, inside_column = grid.world_to_cell(1.75, 1.85)
    outside_row, outside_column = grid.world_to_cell(1.85, 1.75)
    for row, column in (
        (inside_row, inside_column),
        (outside_row, outside_column),
    ):
        grid.slope[row, column] = 37.2
        grid.roughness[row, column] = 0.03
        grid.step[row, column] = 0.10
        grid.cost[row, column] = LETHAL_COST

    changed = grid.allow_robot_footprint_slope_escape_box(
        1.55,
        1.55,
        math.pi / 2.0,
        half_length=0.34,
        half_width=0.20,
        slope_margin_deg=3.0,
    )

    assert changed == 1
    assert grid.cost[inside_row, inside_column] < LETHAL_COST
    assert grid.cost[outside_row, outside_column] == LETHAL_COST


def test_robot_footprint_can_sample_beyond_lidar_ground_blind_spot():
    grid = make_grid(size=31)
    center = 1.55
    x, y = grid.cell_centers()
    distance = np.hypot(x - center, y - center)
    measured_ring = (distance >= 1.15) & (distance <= 1.50)
    grid.elevation[measured_ring] = 0.0
    grid.minimum[measured_ring] = 0.0
    grid.maximum[measured_ring] = 0.0
    grid.point_count[measured_ring] = 1

    changed = grid.fill_robot_footprint(
        center, center, 0.50, sample_radius=1.50
    )

    row, column = grid.world_to_cell(center, center)
    assert changed > 0
    assert grid.known[row, column]
    assert grid.cost[row, column] < LETHAL_COST


def test_small_enclosed_lidar_sampling_gap_is_interpolated():
    grid = make_grid(size=31)
    elevation = np.zeros((31, 31), dtype=np.float32)
    observed = np.ones((31, 31), dtype=bool)
    observed[:, 13:18] = False
    grid.elevation[observed] = elevation[observed]
    grid.minimum[observed] = elevation[observed]
    grid.maximum[observed] = elevation[observed]
    grid.point_count[observed] = 1

    changed = grid.interpolate_small_gaps(0.40)

    assert changed > 0
    assert np.all(grid.known[5:-5, 13:18])
    assert np.all(grid.cost[5:-5, 13:18] < LETHAL_COST)


def test_interpolation_connects_footprint_to_nearby_measured_ground():
    grid = make_grid(size=41)
    center = 2.05
    x, y = grid.cell_centers()
    distance = np.hypot(x - center, y - center)
    measured = (distance >= 0.62) & (distance <= 1.50)
    grid.elevation[measured] = 0.0
    grid.minimum[measured] = 0.0
    grid.maximum[measured] = 0.0
    grid.point_count[measured] = 1
    grid.fill_robot_footprint(
        center, center, 0.50, sample_radius=1.50, recompute=False
    )
    blind_ring = (distance > 0.50) & (distance < 0.62)

    assert np.any(~grid.known[blind_ring])
    changed = grid.interpolate_small_gaps(0.40)

    assert changed > 0
    assert np.all(grid.known[blind_ring])
    assert np.all(grid.inferred[blind_ring])
    assert np.all(grid.cost[blind_ring] < LETHAL_COST)


def test_interpolation_does_not_expand_open_unknown_boundary():
    grid = make_grid(size=31)
    grid.elevation[:, :12] = 0.0
    grid.minimum[:, :12] = 0.0
    grid.maximum[:, :12] = 0.0
    grid.point_count[:, :12] = 1

    grid.interpolate_small_gaps(0.40)

    assert not np.any(grid.known[:, 12:])


def test_interpolation_does_not_bridge_excessive_step_height():
    grid = make_grid(size=31)
    grid.elevation[:, :13] = 0.0
    grid.minimum[:, :13] = 0.0
    grid.maximum[:, :13] = 0.0
    grid.point_count[:, :13] = 1
    grid.elevation[:, 18:] = 0.40
    grid.minimum[:, 18:] = 0.40
    grid.maximum[:, 18:] = 0.40
    grid.point_count[:, 18:] = 1

    for _ in range(3):
        grid.interpolate_small_gaps(0.40)

    assert np.all(np.any(~grid.known[5:-5, 13:18], axis=1))


def test_float32_scan_lines_do_not_leave_unknown_grid_stripes():
    grid = ElevationGrid(
        resolution=0.1,
        width=400,
        height=400,
        origin_x=-20.0,
        origin_y=-20.0,
        limits=TerrainLimits(),
    )
    coordinates = np.arange(-4.0, -2.0, 0.1).astype(np.float32)
    x, y = np.meshgrid(coordinates, coordinates)
    points = np.column_stack((
        x.ravel(), y.ravel(), np.zeros(x.size, dtype=np.float32)
    ))

    grid.update(points)

    assert np.count_nonzero(grid.known) == points.shape[0]


def test_single_low_return_does_not_permanently_poison_flat_elevation():
    grid = make_grid()
    x, y = grid.cell_centers()
    flat = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
    grid.update(flat)

    grid.update(np.array([[0.55, 0.55, -0.12]], dtype=np.float32))
    row, column = grid.world_to_cell(0.55, 0.55)

    assert grid.elevation[row, column] >= -0.04
    assert grid.cost[row, column] < LETHAL_COST

    grid.update(np.array([[0.55, 0.55, 0.0]], dtype=np.float32))

    assert grid.elevation[row, column] == 0.0
    assert grid.cost[row, column] < LETHAL_COST


def test_voxel_downsample_returns_centroid():
    points = np.array([
        [0.01, 0.01, 0.01],
        [0.03, 0.03, 0.03],
        [0.21, 0.01, 0.01],
    ], dtype=np.float32)

    result = voxel_downsample(points, 0.1)

    assert result.shape == (2, 3)
    assert np.any(np.all(np.isclose(result, [0.02, 0.02, 0.02]), axis=1))


def test_adaptive_outlier_filter_removes_isolated_return():
    points = np.array([
        [1.00, 0.00, 0.00],
        [1.04, 0.00, 0.00],
        [1.08, 0.00, 0.00],
        [3.00, 3.00, 1.00],
    ], dtype=np.float32)

    result = adaptive_radius_outlier_filter(
        points,
        sensor_position=np.zeros(3),
        min_neighbors=2,
        base_radius=0.10,
        range_ratio=0.015,
    )

    assert result.shape == (3, 3)
    assert not np.any(np.all(np.isclose(result, points[-1]), axis=1))


def test_adaptive_outlier_filter_keeps_sparse_far_surface():
    points = np.array([
        [10.0, -0.24, 0.0],
        [10.0, -0.12, 0.0],
        [10.0, 0.00, 0.0],
        [10.0, 0.12, 0.0],
        [10.0, 0.24, 0.0],
    ], dtype=np.float32)

    result = adaptive_radius_outlier_filter(
        points,
        sensor_position=np.zeros(3),
        min_neighbors=2,
        base_radius=0.10,
        range_ratio=0.015,
    )
    fixed_radius = adaptive_radius_outlier_filter(
        points,
        sensor_position=np.zeros(3),
        min_neighbors=2,
        base_radius=0.10,
        range_ratio=0.0,
    )

    np.testing.assert_allclose(result, points)
    assert fixed_radius.size == 0


def test_inferred_footprint_meets_configured_cell_support():
    grid = ElevationGrid(
        resolution=0.1,
        width=31,
        height=31,
        origin_x=0.0,
        origin_y=0.0,
        limits=TerrainLimits(min_points_per_cell=2),
    )
    center = 1.55
    x, y = grid.cell_centers()
    distance = np.hypot(x - center, y - center)
    measured_ring = (distance >= 1.15) & (distance <= 1.50)
    grid.elevation[measured_ring] = 0.0
    grid.minimum[measured_ring] = 0.0
    grid.maximum[measured_ring] = 0.0
    grid.point_count[measured_ring] = 2

    grid.fill_robot_footprint(center, center, 0.50, sample_radius=1.50)

    row, column = grid.world_to_cell(center, center)
    assert grid.known[row, column]
    assert grid.point_count[row, column] == 2


def test_geometry_filter_removes_body_and_range_returns():
    points = np.array([
        [0.10, 0.00, 0.00],
        [1.00, 0.00, 0.00],
        [9.00, 0.00, 0.00],
        [1.00, 0.00, 4.00],
    ], dtype=np.float32)

    result = geometry_filter(
        points,
        sensor_position=np.zeros(3),
        min_range=0.2,
        max_range=8.0,
        min_relative_z=-2.0,
        max_relative_z=2.0,
        self_filter_radius=0.4,
    )

    np.testing.assert_allclose(result, [[1.0, 0.0, 0.0]])


def test_geometry_filter_removes_tilted_robot_returns():
    pitch = math.radians(-18.0)
    quaternion = np.array([
        0.0,
        math.sin(pitch / 2.0),
        0.0,
        math.cos(pitch / 2.0),
    ])
    rotation = quaternion_rotation_matrix(quaternion)
    robot_position = np.array([3.6, 1.0, 0.52], dtype=np.float32)
    sensor_position = robot_position + rotation @ np.array(
        [0.0, 0.0, 0.826], dtype=np.float32
    )
    body_return = robot_position + rotation @ np.array(
        [0.40, 0.0, 0.45], dtype=np.float32
    )
    terrain_return = robot_position + rotation @ np.array(
        [0.75, 0.0, -0.25], dtype=np.float32
    )

    result = geometry_filter(
        np.vstack((body_return, terrain_return)),
        sensor_position=sensor_position,
        min_range=0.2,
        max_range=8.0,
        min_relative_z=-2.0,
        max_relative_z=2.0,
        self_filter_radius=0.45,
        self_filter_position=robot_position,
        body_to_map_rotation=rotation,
    )

    np.testing.assert_allclose(result, [terrain_return], atol=1e-6)


def test_quaternion_rotation_matrix_normalizes_input():
    quarter_turn = quaternion_rotation_matrix(
        np.array([0.0, 0.0, math.sqrt(2.0), math.sqrt(2.0)])
    )

    np.testing.assert_allclose(
        quarter_turn @ np.array([1.0, 0.0, 0.0]),
        [0.0, 1.0, 0.0],
        atol=1e-6,
    )
