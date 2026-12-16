#!/usr/bin/env python3
"""Compare four matched inputs with the existing KISS-SLAM backend, without ROS."""

import argparse
import json
from pathlib import Path
import shutil
from time import perf_counter

import numpy as np

from common import BASE_FRONT, BASE_REAR, read_candidate, transform
from d1_max_slam.algorithms.kiss.slam_session import SlamSession


def project(points, pose):
    """Apply the same body exclusion as scan_in_base for finite, untimed XYZ."""
    xyz = transform(pose, points)
    return xyz[np.einsum("ij,ij->i", xyz, xyz) >= 0.75**2]


def run(mode, extrinsics, scans, stamps, config, output):
    """Export one experiment and separate the backend time from input preparation."""
    folder = output / mode
    folder.mkdir()
    session = SlamSession(config)
    elapsed = []
    try:
        if session.deskew:
            raise ValueError("Use an untimed real robot configuration with deskew disabled.")
        for i, (front_ns, rear_ns) in enumerate(stamps):
            with np.load(scans / f"{i:06d}.npz") as frame:
                clouds = [project(frame[side], pose) for side, pose in extrinsics.items()]
            if any(not len(cloud) for cloud in clouds):
                raise ValueError(f"Empty cloud after body filtering at pair {i}.")
            points = np.concatenate(clouds, dtype=np.float32)
            stamp = rear_ns if mode == "B_rear" else front_ns
            started = perf_counter()
            session.process(points, int(stamp))
            elapsed.append(1000 * (perf_counter() - started))
        summary = session.save(folder)
    finally:
        session.close()
    np.savetxt(folder / "processing_ms.txt", elapsed, fmt="%.6f")
    metrics = {
        "mode": mode, "scans": summary["scans"], "map_points": summary["map_points"],
        "submaps": summary["submaps"], "closures": len(summary["accepted_loop_closures"]),
        "process_p50_ms": float(np.median(elapsed)), "process_p95_ms": float(np.percentile(elapsed, 95)),
        "process_total_s": sum(elapsed) / 1000,
        "base_from_sensor": {k: v.tolist() for k, v in extrinsics.items()},
    }
    (folder / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n", encoding="utf-8")
    print(f"{mode}: {summary['scans']} scans, {summary['map_points']} points.", flush=True)
    return metrics


def main():
    """Compare front, rear, nominal dual, and candidate dual inputs in that order."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scans", type=Path)
    parser.add_argument("config", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    matrix, _ = read_candidate(args.candidate)
    variants = {
        "A_front": {"front": BASE_FRONT},
        "B_rear": {"rear": BASE_REAR},
        "C_nominal": {"front": BASE_FRONT, "rear": BASE_REAR},
        "D_candidate": {"front": BASE_FRONT, "rear": BASE_FRONT @ matrix},
    }
    with np.load(args.scans / "index.npz") as index:
        stamps = index["stamps"]
    args.output.mkdir(parents=True, exist_ok=False)
    shutil.copyfile(args.config, args.output / "kiss.yaml")
    shutil.copyfile(args.candidate, args.output / "candidate.json")
    shutil.copyfile(args.scans / "index.npz", args.output / "index.npz")
    results = [run(mode, transforms, args.scans, stamps, args.config, args.output)
               for mode, transforms in variants.items()]
    (args.output / "comparison.json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
