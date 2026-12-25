"""Sample FAST-LIO scans for the dashboard and optionally write the HKU baseline."""

import os

import numpy as np


FIELDS = ("x", "y", "z", "intensity", "normal_x", "normal_y", "normal_z", "curvature")
POINT_BYTES = 4 * len(FIELDS)
PREVIEW_LIMIT = 100_000


def pcd_header(count):
    """Keep the binary payload at a fixed offset as the point count grows."""
    return (
        "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
        f"FIELDS {' '.join(FIELDS)}\n"
        "SIZE 4 4 4 4 4 4 4 4\nTYPE F F F F F F F F\nCOUNT 1 1 1 1 1 1 1 1\n"
        f"WIDTH {count:<20d}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {count:<20d}\nDATA binary\n"
    ).encode("ascii")


def registered_points(message):
    """Pack the upstream PointXYZINormal fields without PCL alignment padding.

    Returns:
        Little-endian float32 rows in PCD order, still in camera_init.

    Raises:
        ValueError: The scan is empty or does not match the upstream contract.
    """
    if message.header.frame_id != "camera_init" or message.height != 1 or not message.width:
        raise ValueError("Expected a nonempty registered scan in camera_init.")
    fields = {field.name: field for field in message.fields}
    if any(k not in fields or fields[k].datatype != 7 or fields[k].count != 1 for k in FIELDS):
        raise ValueError("Expected FAST-LIO PointXYZINormal float32 fields.")
    dtype = np.dtype({
        "names": FIELDS,
        "formats": [">f4" if message.is_bigendian else "<f4"] * len(FIELDS),
        "offsets": [fields[k].offset for k in FIELDS],
        "itemsize": message.point_step,
    })
    raw = np.frombuffer(message.data, dtype=dtype, count=message.width)
    points = np.column_stack([raw[k] for k in FIELDS]).astype("<f4", copy=False)
    points = points[np.isfinite(points[:, :3]).all(axis=1)]
    if not len(points):
        raise ValueError("No finite registered points.")
    return points


class RegisteredMap:
    """Maintain a bounded preview and an optional independent HKU map."""

    def __init__(self, directory, axes, *, preview_only=False):
        """Bind a new session directory and its display-only rotation."""
        self.directory = directory
        self.preview_only = preview_only
        self.axes = axes
        self.partial = directory / "map.pcd.part"
        self.index = directory / "scans.txt"
        self.start_ns = None
        self.bucket = -1
        self.frames = 0
        self.count = 0
        self.index_bytes = 0
        self.pending = None
        self.stride = 1
        self.preview = np.empty((0, 3), dtype="<f4")

    def capture(self, message):
        """Append the first valid scan in each elapsed second, ignoring old stamps.

        Returns:
            A cumulative preview on an accepted scan, otherwise None.

        Raises:
            OSError: A disk write failed. Freeze input and call save to retry.
        """
        stamp = message.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        bucket = 0 if self.start_ns is None else (ns - self.start_ns) // 1_000_000_000
        if self.pending is not None or bucket <= self.bucket:
            return None
        points = registered_points(message)
        if self.start_ns is None:
            self.start_ns = ns
        self.bucket = bucket
        if self.preview_only:
            self._preview(points)
        else:
            self.pending = (points, f"{stamp.sec}.{stamp.nanosec:09d} {len(points)}\n".encode("ascii"))
            self._append()
        return self.preview.tobytes()

    def _append(self):
        """Commit one scan at the previous end offsets, including after a short write."""
        points, line = self.pending
        total = self.count + len(points)
        header = pcd_header(total)
        mode = "r+b" if self.frames else "w+b"
        with self.partial.open(mode) as cloud, self.index.open(mode) as index:
            cloud.seek(len(header) + self.count * POINT_BYTES)
            cloud.write(points.tobytes())
            cloud.seek(0)
            cloud.write(header)
            index.seek(self.index_bytes)
            index.write(line)
        self._preview(points)
        self.index_bytes += len(line)
        self.pending = None

    def _preview(self, points):
        """Add one sampled scan without retaining full resolution on the phone."""
        total = self.count + len(points)
        # Uniformly decimate the entire sequence, including the old prefix,
        # without reading back the map or retaining all previous scans in RAM.
        while total > PREVIEW_LIMIT * self.stride:
            self.preview = self.preview[::2]
            self.stride *= 2
        xyz = points[(-self.count) % self.stride::self.stride, :3]
        display = np.asarray(xyz @ self.axes.T, dtype="<f4")
        self.preview = np.concatenate((self.preview, display))
        self.count = total
        self.frames += 1

    def save(self):
        """Flush the frozen map and publish it atomically, allowing export retries."""
        if self.preview_only:
            raise RuntimeError("Use the TRON2 save service for a preview-only session.")
        if self.pending is not None:
            self._append()
        if not self.count:
            raise RuntimeError("No registered scans to save.")
        target = self.directory / "map.pcd"
        if not self.partial.exists() and target.exists():
            return
        expected = len(pcd_header(self.count)) + self.count * POINT_BYTES
        for path, size in ((self.partial, expected), (self.index, self.index_bytes)):
            with path.open("r+b") as stream:
                if os.fstat(stream.fileno()).st_size != size:
                    raise RuntimeError(f"Incomplete registered map output: {path.name}")
                os.fsync(stream.fileno())
        self.partial.replace(target)

    def discard(self):
        """Remove unfinished scans only when cancelling a run before its first pose."""
        for path in (self.partial, self.index):
            try:
                path.unlink(missing_ok=True)
            except OSError as error:
                print(f"Cannot remove cancelled scan output: {error}")
        self.pending = None
        self.frames = self.count = 0
        self.preview = np.empty((0, 3), dtype="<f4")
