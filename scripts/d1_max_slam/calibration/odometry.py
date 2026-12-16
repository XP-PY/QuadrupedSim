#!/usr/bin/env python3
"""Run independent, sensor-frame KISS-ICP on matched scans."""

import argparse
from pathlib import Path

from kiss_icp.kiss_icp import KissICP
import numpy as np

from d1_max_slam.algorithms.kiss.slam_session import load_slam_config


def run(scans, config, output, reset_at=None):
    """Keep sensor origins independent of the extrinsics being tested."""
    with np.load(scans / "index.npz") as index:
        stamps = index["stamps"]
        start = index["start_ns"]
    settings = load_slam_config(config)
    if settings.odometry.preprocessing.deskew:
        raise ValueError("Use the robot snapshot with deskew disabled for untimed XYZ.")
    boundary = -1
    if reset_at is not None:
        boundary = np.searchsorted((stamps[:, 0] - start) * 1e-9, reset_at)
        if not 0 < boundary < len(stamps):
            raise ValueError("The reset must be strictly inside the paired trajectory.")
    poses = {"front": [], "rear": []}
    for i in range(len(stamps)):
        if i in (0, boundary):
            # Separate KISS local maps prevent reuse of observations across a holdout split.
            streams = {side: KissICP(settings.kiss_icp_config()) for side in poses}
        with np.load(scans / f"{i:06d}.npz") as frame:
            for side, odometry in streams.items():
                points = frame[side]
                points = points[np.einsum("ij,ij->i", points, points) >= 0.75**2]
                if not len(points):
                    raise ValueError(f"No usable {side} returns at pair {i}.")
                odometry.register_frame(points.astype(np.float64), np.empty(0))
                poses[side].append(odometry.last_pose.copy())
    output.mkdir(parents=True, exist_ok=False)
    np.savez(output / "odometry.npz", stamps=stamps, start_ns=start, reset_index=boundary, **poses)
    print(f"Saved {len(stamps)} independent poses per sensor to {output}.")


def main():
    """Parse paired scan, robot configuration and output paths."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scans", type=Path)
    parser.add_argument("config", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--reset-at", type=float, help="Restart both estimators at this bag-relative second.")
    args = parser.parse_args()
    run(args.scans, args.config, args.output, args.reset_at)


if __name__ == "__main__":
    main()
