"""Build dense maps independently of the KISS registration and loop closure grids."""

from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from multiprocessing.reduction import DupFd
import os
import signal
from tempfile import TemporaryFile

from kiss_icp.mapping import VoxelHashMap
from kiss_icp.voxelization import voxel_down_sample
import numpy as np


def transform(points, pose):
    """Project an N-by-3 cloud through a homogeneous rigid transform."""
    return np.einsum("ij,nj->ni", pose[:3, :3], points) + pose[:3, 3]


def write_cloud(path, points):
    """Write XYZ points as a binary little-endian PLY."""
    header = (f"ply\nformat binary_little_endian 1.0\nelement vertex {len(points)}\n"
              "property float x\nproperty float y\nproperty float z\nend_header\n")
    with path.open("wb") as stream:
        stream.write(header.encode("ascii"))
        np.asarray(points, dtype="<f4").tofile(stream)


def _rebuild(fd, scans, poses, voxel_size):
    """Stream an immutable prefix without changing the live writer's file position."""
    # add_points keeps the first hit per voxel and does not evict distant points.
    merged = VoxelHashMap(voxel_size, max_distance=np.inf, max_points_per_voxel=1)
    offset = 0
    for index, count in scans:
        size = count * 3 * np.dtype(np.float32).itemsize
        data = os.pread(fd, size, offset)
        if len(data) != size:
            raise OSError("Incomplete KISS-SLAM scan cache.")
        scan = np.frombuffer(data, dtype=np.float32).reshape(-1, 3)
        merged.add_points(transform(scan, poses[index]))
        offset += size
    return merged.point_cloud()


def _write_snapshot(handle, scans, poses, voxel_size, path):
    """Write the frozen live map in a worker and release its duplicate file descriptor."""
    with os.fdopen(handle.detach(), "rb") as stream:
        points = _rebuild(stream.fileno(), scans, poses, voxel_size)
    write_cloud(path, points)
    return len(points)


class ScanMap:
    """Keep sampled base-frame scans on disk until the optimized poses are available."""

    def __init__(self, voxel_size, scan_stride, live=False, preview_voxel_size=None):
        """Open an anonymous scan file and optionally maintain submap previews."""
        if type(voxel_size) not in (int, float) or not np.isfinite(voxel_size) or voxel_size <= 0:
            raise ValueError("map_output.voxel_size must be finite and positive.")
        if type(scan_stride) is not int or scan_stride < 1:
            raise ValueError("map_output.scan_stride must be a positive integer.")
        if preview_voxel_size is None:
            preview_voxel_size = voxel_size
        if (type(preview_voxel_size) not in (int, float) or not np.isfinite(preview_voxel_size)
                or preview_voxel_size <= 0):
            raise ValueError("map_output.preview_voxel_size must be finite and positive.")
        self.voxel_size = voxel_size
        self.preview_voxel_size = preview_voxel_size
        self.scan_stride = scan_stride
        self.scans = []
        self.cache_bytes = 0
        self._file = TemporaryFile()
        self._preview = {} if live else None
        # A separate interpreter keeps native voxel insertions from blocking ROS
        # callbacks. Spawn avoids forking the running ROS and ray-tracing threads.
        # The parent handles terminal interrupts and drains the writer in close().
        self._writer = ProcessPoolExecutor(
            max_workers=1, mp_context=get_context("spawn"),
            initializer=signal.signal, initargs=(signal.SIGINT, signal.SIG_IGN),
        ) if live else None

    def close(self):
        """Release the temporary scans after the last export."""
        if self._writer is not None:
            self._writer.shutdown()
        self._file.close()

    def add(self, index, points, node):
        """Append a selected scan and update its preview in the original submap frame."""
        if index % self.scan_stride:
            return
        scan = np.asarray(points, dtype=np.float32, order="C")
        scan.tofile(self._file)
        self.cache_bytes += scan.nbytes
        self.scans.append((index, len(scan)))
        if self._preview is not None:
            cloud = transform(scan, node.local_trajectory[-1])
            if node.id in self._preview:
                cloud = np.vstack((self._preview[node.id], cloud))
            self._preview[node.id] = voxel_down_sample(cloud, self.preview_voxel_size)

    def prepare_preview(self, nodes):
        """Freeze keyposes and immutable cloud references before releasing the graph lock."""
        submaps = [(self._preview[node.id], node.keypose.copy())
                   for node in nodes if node.id in self._preview]

        def build():
            """Merge only the preview submaps captured at this scan stamp."""
            clouds = [transform(points, pose) for points, pose in submaps]
            return voxel_down_sample(np.vstack(clouds), self.preview_voxel_size) if clouds else np.empty((0, 3))

        return build

    def preview(self, nodes):
        """Move cached submaps with their latest graph keyposes after loop closures."""
        return self.prepare_preview(nodes)()

    def rebuild(self, poses):
        """Return one voxel grid from the cached prefix covered by the supplied poses."""
        scans = self.scans[:(len(poses) + self.scan_stride - 1) // self.scan_stride]
        return _rebuild(self._file.fileno(), scans, poses, self.voxel_size)

    def write_live(self, path, poses, count):
        """Export the snapshot in a worker, transferring metadata and no raw clouds."""
        if self._writer is None:
            raise RuntimeError("Live map export requires a live session.")
        job = self._writer.submit(
            _write_snapshot, DupFd(self._file.fileno()), self.scans[:count], poses, self.voxel_size, path,
        )
        return job.result()
