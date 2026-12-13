"""Run upstream KISS-SLAM and export its optimized poses and point clouds."""

import json
from pathlib import Path
from tempfile import NamedTemporaryFile
from time import perf_counter

from kiss_icp.kiss_icp import KissICP
from kiss_icp.voxelization import voxel_down_sample
from kiss_slam.config import load_config
from kiss_slam.slam import KissSLAM
import numpy as np
from scipy.spatial.transform import RigidTransform, Rotation
import yaml

from d1_max_slam.algorithms.kiss.plane_refinement import PlaneRefinement
from d1_max_slam.algorithms.kiss.scan_map import ScanMap, transform, write_cloud


def load_slam_config(config_path):
    """Read KISS-SLAM settings from the family file or an upstream standalone YAML."""
    return _load_settings(config_path)[0]


def _load_settings(config_path):
    """Separate project map and simulation settings from upstream defaults."""
    path = Path(config_path)
    try:
        with path.open(encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
    except yaml.YAMLError as error:
        raise ValueError(f"Cannot load KISS-SLAM configuration {path}: {error}") from error
    if not isinstance(document, dict) or "kiss_slam" not in document:
        return load_config(path), None, False, 1.0, "ideal"

    section = document["kiss_slam"]
    settings = section.get("ros__parameters") if isinstance(section, dict) else None
    if not isinstance(settings, dict):
        raise ValueError(f"Expected a kiss_slam.ros__parameters mapping in {path}.")
    output = settings.pop("map_output", None)
    required = {"voxel_size", "scan_stride"}
    if output is not None and (not isinstance(output, dict) or
                               not required <= set(output) <= required | {"preview_voxel_size"}):
        raise ValueError("map_output requires voxel_size and scan_stride, with optional preview_voxel_size.")
    refine = settings.pop("refine_simulated_planes", False)
    if not isinstance(refine, bool):
        raise ValueError("refine_simulated_planes must be a boolean.")
    weight = settings.pop("refined_loop_weight", 1.0)
    if type(weight) not in (int, float) or not 0 < weight <= 1:
        raise ValueError("refined_loop_weight must be greater than zero and at most one.")
    profile = settings.pop("simulated_plane_profile", "ideal")
    if profile not in ("ideal", "noisy"):
        raise ValueError("simulated_plane_profile must be ideal or noisy.")
    # Reuse the upstream file loader so it still computes its dependent defaults.
    with NamedTemporaryFile(mode="w", suffix=".yaml", encoding="utf-8") as stream:
        yaml.safe_dump(settings, stream)
        stream.flush()
        return load_config(Path(stream.name)), output, refine, weight, profile


class IndoorSimulationICP(KissICP):
    """Limit false stationary correspondences from perfectly flat simulated surfaces."""

    def __init__(self, config, refine=True, noisy=False):
        """Start source thinning with optional consecutive-scan plane refinement."""
        super().__init__(config)
        if refine:
            self.registration = PlaneRefinement(self.registration, noisy=noisy, deskew=config.data.deskew)
        self._previous_keys = None

    def voxelize(self, iframe):
        """Thin repeated ICP source samples while retaining the original mapping clouds."""
        source, local_map = super().voxelize(iframe)
        if isinstance(self.registration, PlaneRefinement):
            self.registration.set_scan(local_map, self.last_pose)
        # Motion parallel to a plane can leave exact synthetic hits unchanged
        # in the body frame. Compare whole XYZ triplets, including vertical walls.
        mm = np.ascontiguousarray(np.rint(source * 1000), dtype=np.int32)
        keys = mm.view(np.dtype((np.void, 3 * mm.itemsize))).ravel()
        previous, self._previous_keys = self._previous_keys, keys
        indices = np.arange(len(source))
        if previous is not None:
            repeated = np.isin(keys, previous)
            # At rest almost every hit repeats. Keep enough constraints to restart.
            if np.count_nonzero(~repeated) > 0.02 * len(source):
                # Retain some wall constraints to prevent lateral drift at startup.
                keep = ~repeated | (indices % 8 == 0)
                return source[keep], local_map

        _, bins, counts = np.unique(mm[:, 2], return_inverse=True, return_counts=True)
        dominant = counts[bins] >= 0.1 * len(source)
        keep = ~dominant | (indices % 10 == 0)
        return source[keep], local_map


class MappingKissSlam(KissSLAM):
    """Retain the complete native voxel submaps for global point cloud export."""

    def __init__(self, config, loop_weight=1.0):
        """Start KISS-SLAM with storage for finalized submap points."""
        super().__init__(config)
        self.submap_points = {}
        self.loop_weight = loop_weight

    def compute_closures(self, query_id, query):
        """Scale only accepted loop factors, keeping sequential odometry edges unchanged."""
        if self.loop_weight == 1.0:
            return super().compute_closures(query_id, query)
        accepted, source, target, pose = self.closer.compute(query_id, query, self.local_map_graph)
        if accepted:
            self.closures.append((source, target))
            self.optimizer.add_factor(source, target, pose, self.loop_weight * np.eye(6))
            self.optimize_pose_graph()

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


def deskew_scan(points, last_delta, interval_s):
    """Move hits to the frame end with the previous measured body twist.

    Args:
        points: Body-frame XYZ and signed seconds relative to the scan stamp.
        last_delta: Previous relative transform between two registered scans.
        interval_s: Elapsed seconds over which last_delta was measured.
    """
    if points.shape[1] != 4:
        raise ValueError("Deskew requires the time_offset_s field on both simulated clouds.")
    offsets = points[:, 3]
    if not np.isfinite(offsets).all() or np.any(offsets > 0) or interval_s <= 0:
        raise ValueError("Expected finite nonpositive time offsets and a positive scan interval.")
    times, indices = np.unique(offsets, return_inverse=True)
    # Keep the actual time scale even when the two sensors span different intervals.
    twist = RigidTransform.from_matrix(last_delta).as_exp_coords() / interval_s
    poses = RigidTransform.from_exp_coords(times[:, None] * twist).as_matrix()
    return np.einsum("nij,nj->ni", poses[indices, :3, :3], points[:, :3]) + poses[indices, :3, 3]


def _write_trajectory(path, stamps, poses):
    """Write one XYZ and XYZW pose per nanosecond acquisition stamp in TUM format."""
    with path.open("w", encoding="ascii") as stream:
        for time_ns, pose in zip(stamps, poses, strict=True):
            seconds, nanos = divmod(time_ns, 1_000_000_000)
            row = (*pose[:3, 3], *Rotation.from_matrix(pose[:3, :3]).as_quat())
            stream.write(f"{seconds}.{nanos:09d} " + " ".join(f"{v:.12g}" for v in row) + "\n")


class SlamSession:
    """Keep one KISS-SLAM graph and the acquisition times associated with its poses."""

    def __init__(self, config_path, thin_horizontal_planes=False, live=False):
        """Start a fresh graph with optional simulated-scan processing and live preview."""
        self.config, output, refine, weight, profile = _load_settings(config_path)
        self.deskew = self.config.odometry.preprocessing.deskew
        self.profile = profile if thin_horizontal_planes and refine else None
        self.backend = MappingKissSlam(self.config, weight if self.profile == "ideal" and not self.deskew else 1.0)
        if thin_horizontal_planes:
            self.backend.odometry = IndoorSimulationICP(
                self.config.kiss_icp_config(), refine=refine, noisy=profile == "noisy",
            )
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
        if self.deskew and points.shape[1] != 4:
            raise ValueError("Deskew requires a timed cloud with time_offset_s.")
        if not self.stamps and points.shape[1] == 4:
            # Timing experiments have different odometry errors even without deskew.
            self.backend.loop_weight = 1.0
        # The first two scans do not yet have a measured velocity. Pass an empty
        # time vector to upstream KISS so the same points are corrected only once.
        if self.deskew and len(self.stamps) > 1:
            interval = (self.stamps[-1] - self.stamps[-2]) * 1e-9
            points = deskew_scan(points, self.backend.odometry.last_delta, interval)
        else:
            points = points[:, :3]
        # process_scan may finalize this node and start a new one on this scan.
        node = self.backend.local_map_graph.last_local_map
        # The native Vector3dVector fast path needs contiguous doubles.
        self.backend.process_scan(np.ascontiguousarray(points, dtype=np.float64), np.empty(0))
        if self.scan_map is not None:
            self.scan_map.add(len(self.stamps), points, node)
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
            "map_source": "optimized_scans" if scan_map else "native_slam_map",
            "map_voxel_m": scan_map.voxel_size if scan_map else voxel_size,
            "preview_voxel_m": scan_map.preview_voxel_size if scan_map else voxel_size,
            "map_scans": len(scan_map.scans) if scan_map else len(stamps),
            "map_scan_stride": scan_map.scan_stride if scan_map else 1,
            "cache_bytes": scan_map.cache_bytes if scan_map else 0,
            "simulated_plane_refinement": isinstance(self.backend.odometry.registration, PlaneRefinement),
            "simulated_plane_profile": self.profile,
            "splitting_distance_m": self.backend.local_map_splitting_distance,
            "loop_overlap_threshold": self.backend.closer.overlap_threshold,
            "loop_weight": self.backend.loop_weight,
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
