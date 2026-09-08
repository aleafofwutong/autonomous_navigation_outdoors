import numpy as np
from sensor_msgs.msg import PointField
from std_msgs.msg import Header

from fastlio_terrain_navigation.pointcloud_utils import (
    cloud_to_xyz,
    make_xyzi_cloud,
)


def test_xyzi_cloud_round_trip_preserves_xyz():
    source = np.array([
        [1.0, 2.0, 3.0],
        [-4.5, 0.25, 0.0],
    ], dtype=np.float32)
    message = make_xyzi_cloud(
        Header(frame_id='map'), source, np.array([10.0, 20.0])
    )

    result = cloud_to_xyz(message)

    assert message.header.frame_id == 'map'
    assert message.point_step == 16
    assert message.width == 2
    np.testing.assert_allclose(result, source)


def test_cloud_to_xyz_skips_non_finite_points():
    source = np.array([
        [1.0, 2.0, 3.0],
        [np.nan, 0.0, 0.0],
    ], dtype=np.float32)
    message = make_xyzi_cloud(Header(frame_id='map'), source)

    result = cloud_to_xyz(message)

    np.testing.assert_allclose(result, [[1.0, 2.0, 3.0]])


def test_cloud_to_xyz_accepts_mixed_field_datatypes():
    source = make_xyzi_cloud(
        Header(frame_id='rslidar_head'),
        np.array([[1.0, 2.0, 3.0]], dtype=np.float32),
    )
    source.fields.append(PointField(
        name='ring', offset=16, datatype=PointField.UINT16, count=1
    ))
    source.point_step = 18
    source.row_step = 18
    source.data = bytes(source.data[:16]) + np.uint16(7).tobytes()

    result = cloud_to_xyz(source)

    np.testing.assert_allclose(result, [[1.0, 2.0, 3.0]])
