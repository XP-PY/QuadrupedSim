"""Share point-cloud encoding, rigid transforms and scan pairing across SLAM adapters."""

import numpy as np
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import Header


_XYZ_FIELDS = [
    PointField(name=axis, offset=offset, datatype=PointField.FLOAT32, count=1)
    for axis, offset in zip("xyz", (0, 4, 8))
]
_TIMED_FIELDS = [*_XYZ_FIELDS, PointField(
    name="time_offset_s", offset=12, datatype=PointField.FLOAT32, count=1,
)]


def stamp_ns(stamp):
    """Return a ROS timestamp in integer nanoseconds."""
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def point_cloud(points, frame, stamp):
    """Encode XYZ hits with an optional fourth column of seconds relative to the header."""
    if points.ndim != 2 or points.shape[1] not in (3, 4):
        raise ValueError("Expected XYZ points with optional time_offset_s.")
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
    timed = any(field.name == "time_offset_s" for field in message.fields)
    fields = ("x", "y", "z", "time_offset_s") if timed else ("x", "y", "z")
    hits = read_points_numpy(message, field_names=fields, skip_nans=True)
    xyz = hits[:, :3]
    if transform is not None:
        position, orientation = transform.translation, transform.rotation
        rotation = Rotation.from_quat([orientation.x, orientation.y, orientation.z, orientation.w])
        # A 3-column multiply does not benefit from starting a BLAS thread pool per scan.
        xyz = np.einsum("ij,nj->ni", rotation.as_matrix(), xyz)
        xyz += [position.x, position.y, position.z]
    distance_squared = np.einsum("ij,ij->i", xyz, xyz)
    valid = np.isfinite(distance_squared) & (distance_squared >= min_radius**2)
    if timed:
        valid &= np.isfinite(hits[:, 3])
        return np.column_stack((xyz[valid], hits[valid, 3]))
    return xyz[valid]


class ScanPairs:
    """Match simultaneous front and rear scans in a bounded buffer."""

    def __init__(self, depth=5):
        """Start with no pending scans and accept the first timestamp, including zero."""
        self._depth = depth
        self._pending = {}
        self._last_stamp = -1

    def add(self, side, message):
        """Return a complete front/rear pair once, discarding stale or unmatched frames."""
        stamp = stamp_ns(message.header.stamp)
        if stamp <= self._last_stamp:
            return None
        scans = self._pending.setdefault(stamp, {})
        scans[side] = message
        if len(scans) == 2:
            self._last_stamp = stamp
            self._pending = {t: pair for t, pair in self._pending.items() if t > stamp}
            return scans["front"], scans["rear"]
        if len(self._pending) > self._depth:
            del self._pending[min(self._pending)]
        return None


def fuse_pair(pair, transforms):
    """Combine a synchronized pair in the base frame without substituting a missing scan."""
    clouds = [scan_in_base(msg, transforms[msg.header.frame_id]) for msg in pair]
    if not all(len(cloud) for cloud in clouds):
        return np.empty((0, 3), dtype=np.float32)
    if clouds[0].shape[1] != clouds[1].shape[1]:
        raise ValueError("Both LiDARs must use the same time_offset_s convention.")
    return np.concatenate(clouds, dtype=np.float32)
