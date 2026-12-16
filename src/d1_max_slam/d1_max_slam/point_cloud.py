"""Share point-cloud encoding, rigid transforms and fusion across SLAM adapters."""

import numpy as np
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import Header

from d1_max_slam.scan_pairs import ScanPairs as ScanPairs, stamp_ns


_XYZ_FIELDS = [
    PointField(name=axis, offset=offset, datatype=PointField.FLOAT32, count=1)
    for axis, offset in zip("xyz", (0, 4, 8))
]
_TIMED_FIELDS = [*_XYZ_FIELDS, PointField(
    name="time", offset=12, datatype=PointField.FLOAT32, count=1,
)]


def point_cloud(points, frame, stamp):
    """Encode XYZ hits with an optional fourth column of seconds relative to the header."""
    if points.ndim != 2 or points.shape[1] not in (3, 4):
        raise ValueError("Expected XYZ points with optional acquisition times in seconds.")
    stride = points.shape[1] * 4
    return PointCloud2(
        header=Header(frame_id=frame, stamp=stamp), height=1, width=len(points),
        fields=_TIMED_FIELDS if stride == 16 else _XYZ_FIELDS, is_bigendian=False,
        point_step=stride, row_step=stride * len(points),
        data=np.asarray(points, dtype="<f4").tobytes(), is_dense=True,
    )


def scan_in_base(message, transform, min_radius=0.75):
    """Convert Cartesian points to base coordinates, rejecting nonfinite hits and the chassis.

    Args:
        message: Input PointCloud2 containing XYZ fields.
        transform: Rigid sensor-to-base transform, or None for points already in the base frame.
        min_radius: Minimum Euclidean distance from the body origin in meters.
    """
    # Keep older simulator bags readable. Avoid reinterpreting absolute
    # FLOAT64 timestamps or integer device ticks as relative seconds.
    names = {field.name for field in message.fields if field.datatype == PointField.FLOAT32}
    time_field = next((name for name in ("time_offset_s", "time") if name in names), None)
    fields = ("x", "y", "z", time_field) if time_field else ("x", "y", "z")
    # Humble's read_points_numpy rejects clouds with mixed field types,
    # including those with unrelated integer ring or intensity fields.
    hits = read_points(message, field_names=fields, skip_nans=True)
    xyz = np.column_stack([hits[name] for name in ("x", "y", "z")])
    if transform is not None:
        position, orientation = transform.translation, transform.rotation
        rotation = Rotation.from_quat([orientation.x, orientation.y, orientation.z, orientation.w])
        # A 3-column multiply does not benefit from starting a BLAS thread pool per scan.
        xyz = np.einsum("ij,nj->ni", rotation.as_matrix(), xyz)
        xyz += [position.x, position.y, position.z]
    distance_squared = np.einsum("ij,ij->i", xyz, xyz)
    valid = np.isfinite(distance_squared) & (distance_squared >= min_radius**2)
    if time_field:
        valid &= np.isfinite(hits[time_field])
        return np.column_stack((xyz[valid], hits[time_field][valid]))
    return xyz[valid]


def fuse_pair(pair, transforms):
    """Merge a matched pair using the front header as the relative-time origin."""
    clouds = [scan_in_base(msg, transforms[msg.header.frame_id]) for msg in pair]
    if not all(len(cloud) for cloud in clouds):
        return np.empty((0, 3), dtype=np.float32)
    if clouds[0].shape[1] != clouds[1].shape[1]:
        raise ValueError("Both LiDARs must use the same point time convention.")
    if clouds[1].shape[1] == 4:
        # Preserve absolute acquisition times when expressing both sets of
        # relative offsets against the front header. Never edit the input clouds.
        delta_ns = stamp_ns(pair[1].header.stamp) - stamp_ns(pair[0].header.stamp)
        clouds[1][:, 3] += delta_ns / 1_000_000_000
    return np.concatenate(clouds, dtype=np.float32)
