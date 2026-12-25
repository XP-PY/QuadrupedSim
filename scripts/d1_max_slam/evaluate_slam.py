#!/usr/bin/env python3
"""Score a D1 Max simulation bag against its pose truth and clean dual-Airy scans."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


TRUTH = "/d1_max_slam/ground_truth"
DEFAULT_CLOUDS = ["/front_lidar", "/rear_lidar"]
NS_PER_SECOND = 1_000_000_000


def records(bag, types):
    """Read only selected ROS 2 bag topics and decode them with their expected types."""
    # Offline TUM and PCD scoring also uses this module on machines without ROS.
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions

    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag)), ConverterOptions("", ""))
    names = {topic.name for topic in reader.get_all_topics_and_types()}
    if missing := types.keys() - names:
        raise ValueError(f"Missing bag topics: {', '.join(sorted(missing))}.")
    reader.set_filter(StorageFilter(topics=list(types)))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        yield topic, deserialize_message(data, types[topic])


def stamp(message):
    """Return a message's acquisition time in integer nanoseconds."""
    time = message.header.stamp
    return time.sec * NS_PER_SECOND + time.nanosec


def pose_parts(position, quaternion):
    """Decode a ROS translation and XYZW orientation."""
    return (np.array([position.x, position.y, position.z]),
            Rotation.from_quat([quaternion.x, quaternion.y, quaternion.z, quaternion.w]))


def read_poses(bag, odometry=None):
    """Load body poses and the static base-to-sensor transforms needed for projection."""
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from tf2_msgs.msg import TFMessage

    truth, estimated, extrinsics = {}, {}, {}
    topics = {TRUTH: PoseStamped, "/tf_static": TFMessage}
    if odometry:
        topics[odometry] = Odometry
    for topic, message in records(bag, topics):
        if topic == "/tf_static":
            for item in message.transforms:
                if item.header.frame_id == "base_link":
                    transform = item.transform
                    extrinsics[item.child_frame_id] = pose_parts(transform.translation, transform.rotation)
        elif topic == TRUTH:
            truth[stamp(message)] = pose_parts(message.pose.position, message.pose.orientation)
        else:
            if message.child_frame_id != "base_link":
                raise ValueError(f"Expected {odometry} to express base_link poses.")
            estimated[stamp(message)] = pose_parts(message.pose.pose.position, message.pose.pose.orientation)
    return truth, estimated, extrinsics


def load_tum_poses(path):
    """Read optimized body poses exported with the original scan timestamps."""
    rows = np.loadtxt(path, ndmin=2)
    if rows.shape[1] != 8 or not len(rows) or not np.isfinite(rows).all():
        raise ValueError("Expected finite TUM rows [time, x, y, z, qx, qy, qz, qw].")
    times = np.rint(rows[:, 0] * NS_PER_SECOND).astype(np.int64)
    if np.any(np.diff(times) <= 0):
        raise ValueError("TUM pose timestamps must increase strictly.")
    rotations = Rotation.from_quat(rows[:, 4:8])
    return {time: (row[1:4], rotation) for time, row, rotation in zip(times, rows, rotations, strict=True)}


def trajectory_metrics(truth, estimated):
    """Fit one rigid transform and report error on matching simulation stamps."""
    common = sorted(truth.keys() & estimated.keys())
    if len(common) < 3:
        raise ValueError("At least three odometry poses must match the simulation truth by stamp.")
    ref = np.array([truth[t][0] for t in common])
    est = np.array([estimated[t][0] for t in common])
    ref_mean, est_mean = ref.mean(axis=0), est.mean(axis=0)
    covariance = (est - est_mean).T @ (ref - ref_mean)
    if np.linalg.matrix_rank(covariance) < 2:
        # Straight corridors and in-place turns leave a free rotation in a
        # position-only fit. Resolve it with the initial pair of orientations.
        rotation = truth[common[0]][1] * estimated[common[0]][1].inv()
        alignment = "initial_orientation_and_centroids"
    else:
        u, _, vh = np.linalg.svd(covariance)
        if np.linalg.det(vh.T @ u.T) < 0:
            vh[-1] *= -1
        rotation = Rotation.from_matrix(vh.T @ u.T)
        alignment = "rigid_position_fit"
    translation = ref_mean - rotation.apply(est_mean)
    aligned = {t: (rotation.apply(estimated[t][0]) + translation, rotation * estimated[t][1])
               for t in common}
    errors = np.linalg.norm(np.array([aligned[t][0] for t in common]) - ref, axis=1)

    rpe = []
    # Split on missing estimates so an RPE pair never bridges lost tracking.
    truth_times = np.array(sorted(truth))
    valid = np.isin(truth_times, common)
    segments = np.split(truth_times, np.flatnonzero(np.diff(valid)) + 1)
    longest_gap_ns = 0
    sample_period_ns = int(np.median(np.diff(truth_times)))
    for segment in segments:
        if segment[0] not in estimated:
            longest_gap_ns = max(longest_gap_ns, int(segment[-1] - segment[0]) + sample_period_ns)
            continue
        segment_times = set(segment)
        for first in segment:
            last = first + NS_PER_SECOND
            if last in segment_times:
                rpe.append(relative_error(truth, estimated, first, last))
    translation_rmse, rotation_rmse = map(float, np.sqrt(np.mean(np.square(rpe), axis=0))) if rpe else (None, None)
    endpoint_translation, endpoint_rotation = relative_error(truth, estimated, common[0], common[-1])
    return aligned, (translation, rotation), {
        "alignment": alignment,
        "truth_samples": len(truth),
        "matched_poses": len(common),
        "trajectory_coverage": len(common) / len(truth),
        "longest_estimate_gap_s": longest_gap_ns / NS_PER_SECOND,
        "ate_rmse_m": float(np.sqrt(np.mean(errors**2))),
        "rpe_1s_pairs": len(rpe),
        "rpe_1s_translation_rmse_m": translation_rmse,
        "rpe_1s_rotation_rmse_deg": rotation_rmse,
        "relative_endpoint_translation_m": endpoint_translation,
        "relative_endpoint_rotation_deg": endpoint_rotation,
    }


def relative_error(truth, estimated, start, end):
    """Return translation and rotation errors for the same relative motion."""
    ref_a, ref_b = truth[start], truth[end]
    est_a, est_b = estimated[start], estimated[end]
    gt_step = ref_a[1].inv().apply(ref_b[0] - ref_a[0])
    est_step = est_a[1].inv().apply(est_b[0] - est_a[0])
    gt_turn = ref_a[1].inv() * ref_b[1]
    est_turn = est_a[1].inv() * est_b[1]
    return float(np.linalg.norm(est_step - gt_step)), float(np.degrees((gt_turn.inv() * est_turn).magnitude()))


def add_voxels(cells, points, pose, voxel):
    """Project points with a body pose and keep one sample per map voxel."""
    position, rotation = pose
    coordinates = np.einsum("ij,nj->ni", rotation.as_matrix(), points) + position
    indices = np.floor(coordinates / voxel).astype(np.int32, order="C")
    # Group the three integer coordinates into one key for NumPy's fast scalar unique.
    keys = indices.view(np.dtype((np.void, 3 * indices.dtype.itemsize))).ravel()
    unique = np.unique(keys).view(indices.dtype).reshape(-1, 3)
    cells.update(map(tuple, unique))


def recorded_map(bag, poses, extrinsics, topics, voxel, body_mask, strict=False):
    """Project selected recorded scans using poses and extrinsics for their own bag."""
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import read_points_numpy

    cells = set()
    samples = {topic: set() for topic in topics}
    for topic, message in records(bag, dict.fromkeys(topics, PointCloud2)):
        time = stamp(message)
        if time not in poses:
            continue
        if strict and time in samples[topic]:
            raise ValueError(f"Duplicate clean reference timestamp on {topic}.")
        if strict and any(field.name in ("time", "time_offset_s") for field in message.fields):
            raise ValueError("Use instantaneous XYZ scans from acquisition_profile:=clean as the reference.")
        samples[topic].add(time)
        if message.header.frame_id not in extrinsics:
            raise ValueError(f"Missing base_link TF for {message.header.frame_id}.")
        position, rotation = extrinsics[message.header.frame_id]
        points = read_points_numpy(message, field_names=["x", "y", "z"], skip_nans=True)
        points = rotation.apply(points) + position
        points = points[np.linalg.norm(points, axis=1) >= body_mask]
        add_voxels(cells, points, poses[time], voxel)
    if strict and any(times != poses.keys() for times in samples.values()):
        raise ValueError("The clean bag needs both LiDAR scans at every ground-truth timestamp.")
    if not all(samples.values()) or not cells:
        raise ValueError("No usable map points or missing scans for the selected topics.")
    return (np.asarray(sorted(cells), dtype=float) + 0.5) * voxel


def map_metrics(reference, reconstruction, thresholds):
    """Report symmetric nearest-surface precision, recall, and F-score."""
    # Beyond the largest inclusive threshold, the exact neighbor distance does not affect scores.
    bound = np.nextafter(max(thresholds), np.inf)
    error = cKDTree(reference).query(reconstruction, distance_upper_bound=bound)[0]
    missing = cKDTree(reconstruction).query(reference, distance_upper_bound=bound)[0]
    scores = []
    for distance in thresholds:
        precision = float(np.mean(error <= distance))
        recall = float(np.mean(missing <= distance))
        f_score = 2 * precision * recall / (precision + recall) if precision + recall else 0.0
        scores.append({"threshold_m": distance, "precision": precision, "recall": recall, "f_score": f_score})
    return scores


def write_ply(path, points):
    """Write a binary PLY point cloud in the shared reference frame."""
    header = (f"ply\nformat binary_little_endian 1.0\nelement vertex {len(points)}\n"
              "property float x\nproperty float y\nproperty float z\nend_header\n")
    with path.open("wb") as output:
        output.write(header.encode("ascii"))
        output.write(np.asarray(points, dtype="<f4").tobytes())


def clean_reference(path, truth):
    """Require a clean bag with the same simulated motion at every scan stamp."""
    reference, _, extrinsics = read_poses(path)
    if reference.keys() != truth.keys():
        raise ValueError("Clean reference timestamps do not match the experiment.")
    for stamp_ns, (position, rotation) in truth.items():
        ref_position, ref_rotation = reference[stamp_ns]
        if (np.linalg.norm(ref_position - position) > 1e-6 or
                (ref_rotation.inv() * rotation).magnitude() > 1e-6):
            raise ValueError(f"Different reference pose at {stamp_ns} ns.")
    return extrinsics


def main():
    """Evaluate one experiment bag and export its JSON scores and two point maps."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="ROS 2 bag with both Airy clouds, truth, and static TF.")
    parser.add_argument("--output-dir", type=Path, required=True, help="Directory for the scores and PLY maps.")
    parser.add_argument("--odometry", default="/kiss/odometry", help="Odometry topic with base_link poses.")
    parser.add_argument("--trajectory", type=Path, help="Optimized TUM trajectory produced by a SLAM backend.")
    parser.add_argument("--before-loops", type=Path, help="Evaluate a paired unoptimized odometry.tum file.")
    parser.add_argument("--reference-bag", type=Path,
                        help="Clean synchronized dual-LiDAR bag for scoring a perturbed map.")
    parser.add_argument("--map", type=Path, help="Exported SLAM PLY map in the same frame as --trajectory.")
    parser.add_argument("--lidar", choices=("front", "rear", "dual"), default="front")
    parser.add_argument("--voxel-m", type=float, default=0.025)
    parser.add_argument("--body-mask-m", type=float, default=0.75, help="Exclude returns within this base radius.")
    args = parser.parse_args()
    if not np.isfinite(args.voxel_m) or args.voxel_m <= 0:
        parser.error("--voxel-m must be finite and positive.")
    if not np.isfinite(args.body_mask_m) or args.body_mask_m < 0:
        parser.error("--body-mask-m must be finite and nonnegative.")
    if bool(args.map) != bool(args.trajectory):
        parser.error("Supply --trajectory and --map together for SLAM evaluation.")
    if args.before_loops and not args.trajectory:
        parser.error("--before-loops requires --trajectory and --map.")

    try:
        truth, estimated, extrinsics = read_poses(args.bag, None if args.trajectory else args.odometry)
        reference_tf = extrinsics
        if args.reference_bag:
            reference_tf = clean_reference(args.reference_bag, truth)
        else:
            print("Using input scans for both maps. Supply --reference-bag for an independent clean reference.",
                  file=sys.stderr)
        if args.trajectory:
            estimated = load_tum_poses(args.trajectory)
        aligned, transform, scores = trajectory_metrics(truth, estimated)
        if args.before_loops:
            raw = load_tum_poses(args.before_loops)
            if raw.keys() != estimated.keys():
                raise ValueError("The pre-loop and optimized timestamps must agree.")
            before = trajectory_metrics(truth, raw)[2]
        clouds = DEFAULT_CLOUDS if args.lidar == "dual" else [f"/{args.lidar}_lidar"]
        source = "odometry_reconstruction"
        if args.map:
            import trimesh

            source = "native_slam_map"
            metadata = args.map.with_name("slam.json")
            if args.map.name == "map.ply" and metadata.is_file():
                source = json.loads(metadata.read_text(encoding="utf-8")).get("map_source", source)

            points = np.asarray(trimesh.load(args.map, process=False).vertices)
            points = points[np.isfinite(points).all(axis=1)]
            if not len(points):
                raise ValueError("The exported SLAM map has no finite points.")
            cells = set()
            add_voxels(cells, points, transform, args.voxel_m)
            reconstruction = (np.asarray(sorted(cells), dtype=float) + 0.5) * args.voxel_m
        else:
            reconstruction = recorded_map(
                args.bag, aligned, extrinsics, clouds, args.voxel_m, args.body_mask_m,
            )
        reference = recorded_map(
            args.reference_bag or args.bag, truth, reference_tf, DEFAULT_CLOUDS, args.voxel_m,
            args.body_mask_m, strict=bool(args.reference_bag),
        )
        report = {
            "trajectory": scores,
            "map": {
                "source": source,
                "separate_clean_reference": bool(args.reference_bag),
                "odometry_topic": None if args.map else args.odometry, "lidar": args.lidar,
                "voxel_m": args.voxel_m, "body_mask_m": args.body_mask_m,
                "reference_points": len(reference), "estimated_points": len(reconstruction),
                "scores": map_metrics(reference, reconstruction, (0.05, 0.10)),
            },
        }
        if args.before_loops:
            report["before_loops"] = before
        args.output_dir.mkdir(parents=True, exist_ok=True)
        for name, points in (("reference", reference), ("reconstruction", reconstruction)):
            write_ply(args.output_dir / f"{name}.ply", points)
        text = json.dumps(report, indent=2)
        (args.output_dir / "metrics.json").write_text(text + "\n", encoding="utf-8")
        print(text)
    except (KeyError, OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"SLAM evaluation failed: {error}\n")


if __name__ == "__main__":
    main()
