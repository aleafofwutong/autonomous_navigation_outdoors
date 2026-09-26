import numpy as np
import pytest


pytest.importorskip('grid_map_msgs')

from std_msgs.msg import Header  # noqa: E402

from fastlio_terrain_navigation.terrain_mapper import (  # noqa: E402
    TerrainMapper,
)
from fastlio_terrain_navigation.terrain_mapping_core import (  # noqa: E402
    ElevationGrid,
    TerrainLimits,
)


def test_grid_map_uses_eth_axis_and_eigen_storage_conventions():
    node = object.__new__(TerrainMapper)
    node.grid = ElevationGrid(0.5, 3, 2, -1.0, -2.0, TerrainLimits())
    elevation = np.array([
        [1.0, 2.0, 3.0],
        [4.0, 5.0, 6.0],
    ], dtype=np.float32)
    node.grid.point_count[:] = 1
    node.grid.elevation[:] = elevation
    node.grid.slope[:] = 0.0
    node.grid.roughness[:] = 0.0
    node.grid.step[:] = 0.0
    node.grid.cost[:] = 0
    node.red_boundary = np.zeros((2, 3), dtype=bool)
    node.red_boundary[0, 1] = True

    message = node._grid_map_message(Header(frame_id='map'))
    layer = message.data[0]

    assert layer.layout.dim[0].label == 'column_index'
    assert layer.layout.dim[0].size == 2
    assert layer.layout.dim[0].stride == 6
    assert layer.layout.dim[1].label == 'row_index'
    assert layer.layout.dim[1].size == 3
    assert layer.layout.dim[1].stride == 3
    assert layer.data == pytest.approx([6.0, 5.0, 4.0, 3.0, 2.0, 1.0])
    reconstructed = np.asarray(layer.data).reshape((3, 2), order='F')
    np.testing.assert_array_equal(
        reconstructed,
        np.array([[6.0, 3.0], [5.0, 2.0], [4.0, 1.0]]),
    )

    # ETH GridMap index [0, 0] is the positive-x/positive-y cell. It must
    # contain ElevationGrid's final y row and final x column.
    assert reconstructed[0, 0] == elevation[-1, -1]
    assert reconstructed[-1, -1] == elevation[0, 0]

    red_layer = message.data[message.layers.index('red_boundary')]
    red_values = np.asarray(red_layer.data).reshape((3, 2), order='F')
    expected_red = np.flip(node.red_boundary.astype(np.float32), axis=(0, 1)).T
    np.testing.assert_array_equal(red_values, expected_red)

    traversability = message.data[message.layers.index('traversability')]
    traversability_values = np.asarray(traversability.data).reshape(
        (3, 2), order='F'
    )
    assert traversability_values[1, 1] == 1.0
