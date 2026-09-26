"""Small PointCloud2 conversion helpers used by the terrain nodes."""

import copy
import struct

import numpy as np
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2


def cloud_to_xyz(message: PointCloud2) -> np.ndarray:
    """Read x/y/z by field name, including organized FAST-LIO clouds."""
    if not message.data:
        return np.empty((0, 3), dtype=np.float32)
    fields = ('x', 'y', 'z')
    structured = point_cloud2.read_points(
        message,
        field_names=fields,
        skip_nans=True,
    )
    points = np.column_stack([structured[field] for field in fields])
    return np.ascontiguousarray(points.reshape(-1, 3), dtype=np.float32)


def transform_cloud_xyz(message: PointCloud2, xyz, header=None) -> PointCloud2:
    """Copy a cloud and replace XYZ while retaining every other field.

    The number and ordering of points must not change. This is intended for
    rigid registration of organized lidar clouds whose intensity, ring and
    per-point timestamp fields are needed by downstream perception.
    """
    xyz = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    point_count = int(message.width) * int(message.height)
    if xyz.shape[0] != point_count:
        raise ValueError('xyz length must match the complete cloud layout')
    if message.is_bigendian:
        endian = '>'
    else:
        endian = '<'
    fields = {field.name: field for field in message.fields}
    for name in ('x', 'y', 'z'):
        field = fields.get(name)
        if (
            field is None
            or field.datatype != PointField.FLOAT32
            or field.count != 1
            or field.offset + 4 > message.point_step
        ):
            raise ValueError(f'cloud requires scalar float32 field {name}')
    expected_size = int(message.row_step) * int(message.height)
    if len(message.data) < expected_size:
        raise ValueError('cloud data is shorter than its declared layout')

    result = copy.deepcopy(message)
    if header is not None:
        result.header = header
    data = bytearray(message.data)
    offsets = tuple(fields[name].offset for name in ('x', 'y', 'z'))
    point_index = 0
    for row in range(int(message.height)):
        row_offset = row * int(message.row_step)
        for column in range(int(message.width)):
            point_offset = row_offset + column * int(message.point_step)
            for coordinate, field_offset in zip(xyz[point_index], offsets):
                struct.pack_into(
                    endian + 'f', data, point_offset + field_offset,
                    float(coordinate),
                )
            point_index += 1
    result.data = bytes(data)
    result.is_dense = bool(message.is_dense and np.isfinite(xyz).all())
    return result


def make_xyzi_cloud(header, xyz, intensity=None) -> PointCloud2:
    """Create a compact xyz/intensity float32 point cloud."""
    xyz = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    if intensity is None:
        intensity = np.zeros(xyz.shape[0], dtype=np.float32)
    intensity = np.asarray(intensity, dtype=np.float32).reshape(-1)
    if intensity.size != xyz.shape[0]:
        raise ValueError('intensity length must match xyz point count')

    packed = np.empty((xyz.shape[0], 4), dtype=np.float32)
    packed[:, :3] = xyz
    packed[:, 3] = intensity
    message = PointCloud2()
    message.header = header
    message.height = 1
    message.width = xyz.shape[0]
    message.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(
            name='intensity', offset=12,
            datatype=PointField.FLOAT32, count=1,
        ),
    ]
    message.is_bigendian = False
    message.point_step = 16
    message.row_step = message.point_step * message.width
    message.data = packed.tobytes()
    message.is_dense = bool(np.isfinite(packed).all())
    return message
