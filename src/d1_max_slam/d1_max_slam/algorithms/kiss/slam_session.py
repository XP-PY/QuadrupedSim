"""Run upstream KISS-SLAM and export its optimized poses and point clouds."""

import json
from pathlib import Path
from tempfile import NamedTemporaryFile
from time import perf_counter

from kiss_icp.voxelization import voxel_down_sample
from kiss_slam.config import load_config
from kiss_slam.slam import KissSLAM
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from d1_max_slam.algorithms.kiss.scan_map import ScanMap, transform, write_cloud


def load_slam_config(config_path):
    """Read KISS-SLAM settings from the family file or an upstream standalone YAML."""
    return _load_settings(config_path)[0]


def _load_settings(config_path):
    """Separate map export settings from the upstream KISS-SLAM configuration."""
    path = Path(config_path)
    try:
        with path.open(encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
    except yaml.YAMLError as error:
        raise ValueError(f"Cannot load KISS-SLAM configuration {path}: {error}") from error
    if not isinstance(document, dict) or "kiss_slam" not in document:
        return load_config(path), None

    section = document["kiss_slam"]
    settings = section.get("ros__parameters") if isinstance(section, dict) else None
    if not isinstance(settings, dict):
        raise ValueError(f"Expected a kiss_slam.ros__parameters mapping in {path}.")
    output = settings.pop("map_output", None)
    required = {"voxel_size", "scan_stride"}
    if output is not None and (not isinstance(output, dict) or
                               not required <= set(output) <= required | {"preview_voxel_size"}):
        raise ValueError("map_output requires voxel_size and scan_stride, with optional preview_voxel_size.")
    # Reuse the upstream file loader so it still computes its dependent defaults.
    with NamedTemporaryFile(mode="w", suffix=".yaml", encoding="utf-8") as stream:
        yaml.safe_dump(settings, stream)
        stream.flush()
        return load_config(Path(stream.name)), output


class MappingKissSlam(KissSLAM):
    """Retain the complete native voxel submaps for global point cloud export."""

    def __init__(self, config):
        """Start KISS-SLAM with storage for finalized submap points."""
        super().__init__(config)
        self.submap_points = {}

    def generate_new_node(self):
        """Keep the mapped voxels before the backend clears them at a submap boundary."""
        submap_id = self.local_map_graph.last_id
        # The loop closure cloud contains only voxels dense enough to estimate normals.
        points = voxel_down_sample(self.voxel_grid.point_cloud(), self.local_map_voxel_size)
        super().generate_new_node()
        self.submap_points[submap_id] = points

    def odometry_poses(self):
        """Chain local motions without loop edges, skipping duplicated boundary poses."""
        start = np.eye(4)
        poses = []
        for node in self.local_map_graph.local_maps():
            poses.extend(start @ pose for pose in node.local_trajectory[1 if node.id else 0:])
            if poses:
                start = poses[-1]
        return poses


def _write_trajectory(path, stamps, poses):
    """Write one XYZ and XYZW pose per nanosecond acquisition stamp in TUM format."""
    with path.open("w", encoding="ascii") as stream:
        for time_ns, pose in zip(stamps, poses, strict=True):
            seconds, nanos = divmod(time_ns, 1_000_000_000)
            row = (*pose[:3, 3], *Rotation.from_matrix(pose[:3, :3]).as_quat())
            stream.write(f"{seconds}.{nanos:09d} " + " ".join(f"{v:.12g}" for v in row) + "\n")


class SlamSession:
    """Keep one KISS-SLAM graph and the acquisition times associated with its poses."""

    def __init__(self, config_path, live=False, deskew=None):
        """Start the upstream estimator with optional live preview and deskew override."""
        self.config, output = _load_settings(config_path)
        if deskew is not None:
            self.config.odometry.preprocessing.deskew = deskew
        self.deskew = self.config.odometry.preprocessing.deskew
        self.backend = MappingKissSlam(self.config)
        self.timed_scans = 0
        self.stamps = []
        self.scan_map = ScanMap(**output, live=live) if output else None
        self.live = live
        self._saved_points = None

    def close(self):
        """Release scan storage once no further scans or exports are needed."""
        if self.scan_map is not None:
            self.scan_map.close()

    def process(self, points, stamp):
        """Register a base-frame scan and return its current map-to-base transform."""
        if self.stamps and stamp <= self.stamps[-1]:
            raise ValueError("KISS-SLAM scan timestamps must be strictly increasing.")
        xyz = np.ascontiguousarray(points[:, :3], dtype=np.float64)
        times = np.empty(0)
        # KISS normalizes the time span internally. A constant timestamp has no span.
        if points.shape[1] == 4 and np.ptp(points[:, 3]) > 0:
            times = np.ascontiguousarray(points[:, 3], dtype=np.float64)

        # process_scan may finalize this node and start a new one on this scan.
        node = self.backend.local_map_graph.last_local_map
        index = len(self.stamps)
        export_points = None
        if self.scan_map is not None and index % self.scan_map.scan_stride == 0:
            # KISS-SLAM does not return the registered cloud. Reproduce only the
            # export sample with the same native preprocessor and pre-update delta.
            icp = self.backend.odometry
            export_points = icp.preprocessor.preprocess(xyz, times, icp.last_delta)
        self.backend.process_scan(xyz, times)
        if export_points is not None:
            self.scan_map.add(index, export_points, node)
        self.timed_scans += int(times.size > 0)
        self._saved_points = None
        self.stamps.append(stamp)
        return self.backend.local_map_graph.last_local_map.endpose

    def map_points(self):
        """Return the last export, a live preview, or the current native map."""
        if self.live and self.scan_map is not None:
            return self.scan_map.preview(self.backend.local_map_graph.local_maps())
        if self._saved_points is not None:
            return self._saved_points
        return self._native_map_points()

    def _native_map_points(self):
        """Join the algorithm's finalized and active submaps in the optimized map frame."""
        clouds = []
        for node in self.backend.local_map_graph.local_maps():
            if node.id in self.backend.submap_points:
                points = self.backend.submap_points[node.id]
            elif len(node.local_trajectory) > (1 if node.id else 0):
                points = self.backend.voxel_grid.point_cloud()
            else:
                continue
            clouds.append(transform(points, node.keypose))
        if not clouds:
            return np.empty((0, 3))
        return voxel_down_sample(np.vstack(clouds), self.config.local_mapper.voxel_size)

    def prepare_save(self, directory):
        """Freeze the graph and scan prefix, returning a single-use export operation.

        Call while scan processing is paused. Registration can resume as soon as
        this returns. Keep the session open until the operation has completed.
        """
        started = perf_counter()
        if not self.stamps:
            raise ValueError("KISS-SLAM has not processed any scans.")
        output = Path(directory)
        output.mkdir(parents=True, exist_ok=True)
        last = self.backend.local_map_graph.last_local_map
        if len(last.local_trajectory) > (1 if last.id else 0):
            self.backend.generate_new_node()
        poses = self.backend.poses
        stamps = self.stamps.copy()
        odometry = self.backend.odometry_poses()
        if not len(poses) == len(odometry) == len(stamps):
            raise RuntimeError("KISS-SLAM export does not contain a complete trajectory.")
        # Finalized clouds are immutable. Copy their keyposes before later loop updates.
        submaps = [(node.keypose.copy(), self.backend.submap_points[node.id])
                   for node in self.backend.local_map_graph.local_maps()
                   if node.id in self.backend.submap_points]
        voxel_size = self.config.local_mapper.voxel_size
        with NamedTemporaryFile(suffix=".g2o") as graph:
            self.backend.optimizer.write_graph(graph.name)
            graph_bytes = graph.read()
        scan_map = self.scan_map
        summary = {
            "scans": len(stamps),
            "deskew": self.deskew,
            "timed_scans": self.timed_scans,
            "map_source": "optimized_scans" if scan_map else "native_slam_map",
            "map_voxel_m": scan_map.voxel_size if scan_map else voxel_size,
            "preview_voxel_m": scan_map.preview_voxel_size if scan_map else voxel_size,
            "map_scans": len(scan_map.scans) if scan_map else len(stamps),
            "map_scan_stride": scan_map.scan_stride if scan_map else 1,
            "cache_bytes": scan_map.cache_bytes if scan_map else 0,
            "splitting_distance_m": self.backend.local_map_splitting_distance,
            "loop_overlap_threshold": self.backend.closer.overlap_threshold,
            "submaps": len(submaps),
            "accepted_loop_closures": [[int(a), int(b)] for a, b in self.backend.get_closures()],
            "snapshot_s": perf_counter() - started,
        }

        def export():
            """Rebuild the frozen map and write matching graph, trajectories and metadata."""
            native = voxel_down_sample(np.vstack([transform(xyz, pose) for pose, xyz in submaps]), voxel_size)
            if scan_map and self.live:
                points = None
                count = scan_map.write_live(output / "map.ply", poses, summary["map_scans"])
            else:
                points = scan_map.rebuild(poses) if scan_map else native
                count = len(points)
                write_cloud(output / "map.ply", points)
            if not count or not len(native):
                raise RuntimeError("KISS-SLAM export does not contain a map.")
            _write_trajectory(output / "trajectory.tum", stamps, poses)
            _write_trajectory(output / "odometry.tum", stamps, odometry)
            if scan_map:
                write_cloud(output / "map_native.ply", native)
            (output / "graph.g2o").write_bytes(graph_bytes)
            summary.update(map_points=count, native_map_points=len(native), save_s=perf_counter() - started)
            (output / "slam.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
            return summary, points

        return export

    def save(self, directory):
        """Synchronously export the current session and retain the offline map."""
        summary, self._saved_points = self.prepare_save(directory)()
        return summary
