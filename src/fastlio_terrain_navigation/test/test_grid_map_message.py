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


def test_grid_map_uses_eigen_compatible_column_major_storage():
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

    message = node._grid_map_message(Header(frame_id='map'))
    layer = message.data[0]

    assert layer.layout.dim[0].label == 'column_index'
    assert layer.layout.dim[0].size == 3
    assert layer.layout.dim[0].stride == 6
    assert layer.layout.dim[1].label == 'row_index'
    assert layer.layout.dim[1].size == 2
    assert layer.layout.dim[1].stride == 2
    assert layer.data == pytest.approx([1.0, 4.0, 2.0, 5.0, 3.0, 6.0])
    reconstructed = np.asarray(layer.data).reshape((2, 3), order='F')
    np.testing.assert_array_equal(reconstructed, elevation)
