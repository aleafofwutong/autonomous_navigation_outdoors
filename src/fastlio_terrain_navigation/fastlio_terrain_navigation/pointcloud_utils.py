"""Small PointCloud2 conversion helpers used by the terrain nodes."""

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
