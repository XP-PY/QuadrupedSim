#!/usr/bin/env python3
"""Run the same KISS-SLAM backend on a recorded D1 Max point cloud stream."""

import argparse
from pathlib import Path

from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
from tqdm import tqdm

from d1_max_slam.algorithms.kiss.slam_session import SlamSession
from d1_max_slam.lidar_extrinsics import load_extrinsics, ros_transform
from d1_max_slam.point_cloud import fuse_pair, scan_in_base
from d1_max_slam.scan_pairs import DEFAULT_PAIR_TOLERANCE_MS, ScanPairs, stamp_ns
from evaluate_slam import records


DEFAULT_CONFIG = Path(__file__).resolve().parents[2] / "src/d1_max_slam/config/algorithms/kiss.yaml"


def lidar_transforms(bag, extrinsics_path):
    """Use either an explicit robot snapshot or the bag's recorded static transforms."""
    if extrinsics_path is None:
        return {item.child_frame_id: item.transform
                for _, message in records(bag, {"/tf_static": TFMessage})
                for item in message.transforms if item.header.frame_id == "base_link"}
    return {frame: ros_transform(matrix) for frame, matrix in load_extrinsics(extrinsics_path).items()}


def main():
    """Run KISS-SLAM in acquisition order and export the optimized map."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG,
                        help="KISS family settings or a standalone KISS-SLAM YAML file.")
    parser.add_argument("--lidar", choices=("front", "rear", "dual"), default="dual")
    parser.add_argument("--lidar-extrinsics", type=Path,
                        help="Use this robot extrinsics YAML instead of recorded /tf_static.")
    parser.add_argument("--pair-tolerance-ms", type=float, default=DEFAULT_PAIR_TOLERANCE_MS,
                        help="Maximum dual LiDAR header skew in ms (default: %(default)s).")
    parser.add_argument("--deskew", action=argparse.BooleanOptionalAction, default=None,
                        help="Override upstream KISS-ICP deskewing for this run.")
    args = parser.parse_args()
    sides = ("front", "rear") if args.lidar == "dual" else (args.lidar,)
    topics = {f"/{side}_lidar": side for side in sides}
    session = None
    try:
        transforms = lidar_transforms(args.bag, args.lidar_extrinsics)
        session = SlamSession(args.config, deskew=args.deskew)
        pairs = ScanPairs(tolerance_ms=args.pair_tolerance_ms)
        for topic, message in tqdm(records(args.bag, dict.fromkeys(topics, PointCloud2)), unit="scan"):
            reference = message
            if args.lidar == "dual":
                pair = pairs.add(topics[topic], message)
                if pair is None:
                    continue
                reference = pair[0]
                points = fuse_pair(pair, transforms)
            else:
                points = scan_in_base(message, transforms[message.header.frame_id])
            if len(points):
                session.process(points, stamp_ns(reference.header.stamp))
        if args.lidar == "dual" and not session.stamps:
            raise ValueError("No usable front/rear scan pairs. Check both topics and matching timestamps.")
        summary = session.save(args.output_dir)
        print(f"Saved {summary['scans']} poses ({summary['timed_scans']} timed), "
              f"{summary['map_points']} points and "
              f"{len(summary['accepted_loop_closures'])} accepted closures to {args.output_dir}.")
    except (KeyError, OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"KISS-SLAM failed: {error}\n")
    finally:
        if session is not None:
            session.close()


if __name__ == "__main__":
    main()
