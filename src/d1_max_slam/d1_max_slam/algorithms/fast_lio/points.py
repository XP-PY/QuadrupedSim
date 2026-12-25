"""Encode AIRY scans for the FAST-LIO mapping and localization front ends."""

import numpy as np

from d1_max_slam.scan_pairs import stamp_ns


# Match sensor_msgs/PointField constants without requiring ROS for offline checks.
_UINT16, _FLOAT32, _FLOAT64 = 4, 7, 8
_TYPES = {_UINT16: "u2", _FLOAT32: "f4", _FLOAT64: "f8"}
POINT_DTYPE = np.dtype([
    ("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"),
    ("time", "<f4"), ("ring", "<u2"),
], align=True)
ROBOSENSE_DTYPE = np.dtype([
    ("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"),
    ("ring", "<u2"), ("timestamp", "<f8"),
])


def simulated_robosense_scan(message):
    """Encode simulator firing times for the TRON2 XYZIRT parser.

    TRON2 takes the first valid point as the time origin. Move the header to
    that instant even if the simulator dropped the first scan columns. The
    direct parser only uses XYZ and time, so unsimulated channels stay zero.
    """
    start_ns, timed = convert_scan(message, "simulation")
    points = np.zeros(len(timed), dtype=ROBOSENSE_DTYPE)
    for axis in "xyz":
        points[axis] = timed[axis]
    points["timestamp"] = start_ns * 1e-9 + timed["time"].astype(np.float64)
    return round(points["timestamp"][0] * 1e9), points


def _read_fields(message, required):
    """View the selected scalar fields, respecting point padding and row strides."""
    fields = {field.name: field for field in message.fields}
    for name, datatype in required.items():
        field = fields.get(name)
        if field is None or field.datatype != datatype or field.count != 1:
            raise ValueError(f"Expected a scalar {name} field with PointField type {datatype}.")
    if message.row_step < message.width * message.point_step:
        raise ValueError("PointCloud2 row_step is shorter than a row of points.")
    endian = ">" if message.is_bigendian else "<"
    dtype = np.dtype({
        "names": list(required),
        "formats": [endian + _TYPES[code] for code in required.values()],
        "offsets": [fields[name].offset for name in required],
        "itemsize": message.point_step,
    })
    return np.ndarray(
        (message.height, message.width), dtype=dtype, buffer=message.data,
        strides=(message.row_step, message.point_step),
    ).reshape(-1)


def convert_scan(message, sensor, *, microseconds=False):
    """Return a scan-start timestamp in nanoseconds and timed points in firing order.

    Args:
        message: Airy PointCloud2 in the original LiDAR frame.
        sensor: 'robot' for absolute timestamp seconds or 'simulation' for
            seconds relative to the end of the sweep.
        microseconds: Encode relative times for the original localization
            parser, which divides the field by 1000 to obtain milliseconds.

    Raises:
        ValueError: The layout, timing or channel numbers are incompatible.
    """
    required = dict.fromkeys("xyz", _FLOAT32)
    if sensor == "robot":
        required.update(intensity=_FLOAT32, ring=_UINT16, timestamp=_FLOAT64)
    elif sensor == "simulation":
        required.update(time=_FLOAT32)
    else:
        raise ValueError("Select robot or simulation Airy input.")
    raw = _read_fields(message, required)
    hits = raw[np.isfinite(raw["x"]) & np.isfinite(raw["y"]) & np.isfinite(raw["z"])]
    if not len(hits):
        raise ValueError("No finite Airy returns in this scan.")

    stamp = message.header.stamp
    start_ns = stamp_ns(stamp)
    points = np.zeros(len(hits), dtype=POINT_DTYPE)
    for axis in "xyz":
        points[axis] = hits[axis]
    if sensor == "robot":
        # Subtract the epoch before converting to float32. A Unix timestamp in
        # float64 can round slightly below the integer-nanosecond header.
        times = (hits["timestamp"] - stamp.sec) - stamp.nanosec * 1e-9
        if np.any(hits["ring"] >= 96):
            raise ValueError("Expected Airy-96 channels in the range 0 to 95.")
        points["intensity"] = hits["intensity"]
        points["ring"] = hits["ring"]
    else:
        # MuJoCo has no intensity or ring fields. The direct, timed upstream
        # path ignores ring and uses intensity only for visualization.
        offsets = hits["time"].astype(np.float64)
        if not np.isfinite(offsets).all() or offsets.max() > 0:
            raise ValueError("Expected finite simulation times relative to the scan end.")
        # Avoid a negative first ROS stamp from float32(-0.1) rounding.
        shift_ns = max(-start_ns, round(offsets.min() * 1e9))
        start_ns += shift_ns
        times = offsets - shift_ns * 1e-9
    # Reject unit or epoch mistakes, allowing real sweep periods to jitter around 100 ms.
    if not np.isfinite(times).all() or times.min() < -1e-6 or times.max() >= 0.2:
        raise ValueError("Expected Airy point times in seconds within a single sweep.")
    if times.max() - times.min() < 1e-6:
        raise ValueError("FAST-LIO needs distinct acquisition times within a scan.")
    points["time"] = np.maximum(times, 0.0) * (1e6 if microseconds else 1.0)
    # Upstream checks the last point for timed input and uses it for IMU synchronization.
    if np.any(np.diff(points["time"]) < 0):
        points = points[np.argsort(points["time"], kind="stable")]
    return start_ns, points
