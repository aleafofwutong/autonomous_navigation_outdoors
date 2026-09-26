import numpy as np
from sensor_msgs.msg import PointField
from std_msgs.msg import Header

from fastlio_terrain_navigation.pointcloud_utils import (
    cloud_to_xyz,
    make_xyzi_cloud,
    transform_cloud_xyz,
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


def test_transform_cloud_xyz_preserves_semantic_fields_and_organization():
    source = make_xyzi_cloud(
        Header(frame_id='rslidar_head'),
        np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], dtype=np.float32),
        np.array([31.0, 47.0], dtype=np.float32),
    )
    original = np.frombuffer(source.data, dtype=np.float32).reshape(2, 4)
    source.height = 2
    source.width = 1
    source.row_step = source.point_step
    source.fields.extend([
        PointField(name='ring', offset=16, datatype=PointField.UINT16, count=1),
        PointField(name='timestamp', offset=18, datatype=PointField.FLOAT64, count=1),
    ])
    source.point_step = 26
    source.row_step = 26
    records = bytearray()
    for index in range(2):
        records.extend(original[index].tobytes())
        records.extend(np.uint16(index + 7).tobytes())
        records.extend(np.float64(100.25 + index).tobytes())
    source.data = bytes(records)

    output_header = Header(frame_id='map')
    result = transform_cloud_xyz(
        source,
        np.array([[11.0, 12.0, 13.0], [14.0, 15.0, 16.0]]),
        output_header,
    )

    assert result.header.frame_id == 'map'
    assert (result.height, result.width, result.row_step) == (2, 1, 26)
    assert [(field.name, field.offset, field.datatype) for field in result.fields] == [
        (field.name, field.offset, field.datatype) for field in source.fields
    ]
    first = result.data[:26]
    second = result.data[26:52]
    assert np.frombuffer(first[12:16], dtype=np.float32)[0] == 31.0
    assert np.frombuffer(second[12:16], dtype=np.float32)[0] == 47.0
    assert np.frombuffer(first[16:18], dtype=np.uint16)[0] == 7
    assert np.frombuffer(second[16:18], dtype=np.uint16)[0] == 8
    assert np.frombuffer(first[18:26], dtype=np.float64)[0] == 100.25
    assert np.frombuffer(second[18:26], dtype=np.float64)[0] == 101.25
    np.testing.assert_allclose(cloud_to_xyz(result), [
        [11.0, 12.0, 13.0], [14.0, 15.0, 16.0],
    ])
