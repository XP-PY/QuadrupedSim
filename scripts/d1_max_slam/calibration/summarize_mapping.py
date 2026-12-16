#!/usr/bin/env python3
"""Measure map coverage, local surface spread and stopped-pose scatter without ground truth."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from common import transform


def read_cloud(path, count):
    """Read XYZ from this project's binary little-endian scan-map export."""
    with path.open("rb") as stream:
        header = [stream.readline() for _ in range(7)]
        if header != [b"ply\n", b"format binary_little_endian 1.0\n",
                      f"element vertex {count}\n".encode("ascii"),
                      b"property float x\n", b"property float y\n", b"property float z\n",
                      b"end_header\n"]:
            raise ValueError(f"Unexpected scan-map format in {path}.")
        return np.fromfile(stream, dtype="<f4").reshape(count, 3)


def surface_metrics(cloud):
    """Estimate the RMS normal spread in equal-sized local neighborhoods."""
    # Exclude most floor/ceiling returns so large flat regions cannot dominate the score.
    region = cloud[(cloud[:, 2] >= -.25) & (cloud[:, 2] <= 1.75)]
    if len(region) < 24:
        raise ValueError("Insufficient returns in the body-height band.")
    cells = np.unique(np.floor(region[:, :2] / .2).astype(np.int32), axis=0)
    tree = cKDTree(region)
    samples = np.random.default_rng(42).choice(region, min(len(region), 20000), replace=False)
    distance, ids = tree.query(samples, k=24)
    valid = distance[:, -1] <= .2
    if not valid.any():
        raise ValueError("No sufficiently dense surface samples.")
    patches = region[ids[valid]].astype(float)
    patches -= patches.mean(axis=1, keepdims=True)
    cov = patches.transpose(0, 2, 1) @ patches / patches.shape[1]
    spread = np.sqrt(np.maximum(np.linalg.eigvalsh(cov)[:, 0], 0)) * 1000
    return {"occupied_xy_cells": len(cells), "dense_fraction": float(valid.mean()),
            "spread_p50_mm": float(np.median(spread)), "spread_p90_mm": float(np.percentile(spread, 90))}


def summarize(folder, stamps, times, stops):
    """Check the paired time axis before measuring each stopped interval separately."""
    metrics = json.loads((folder / "metrics.json").read_text(encoding="utf-8"))
    trajectory = np.loadtxt(folder / "trajectory.tum", ndmin=2)
    column = 1 if folder.name == "B_rear" else 0
    if (len(trajectory) != len(times) or not np.all(np.isfinite(trajectory))
            or not np.allclose(trajectory[:, 0], stamps[:, column] * 1e-9, rtol=0, atol=1e-6)):
        raise ValueError(f"Mismatched trajectory in {folder}.")
    scatter = []
    for start, end in stops:
        xyz = trajectory[(times >= start) & (times < end), 1:4]
        if len(xyz) < 3:
            raise ValueError("Every stationary window needs at least three scans.")
        scatter.extend(np.linalg.norm(xyz - np.median(xyz, axis=0), axis=1))
    cloud = read_cloud(folder / "map.ply", metrics["map_points"])
    metrics.pop("base_from_sensor")
    return {**metrics, **surface_metrics(cloud), "stopped_p95_cm": 100 * np.percentile(scatter, 95)}


def compare_patch(output, scans, times, pairs, bounds):
    """Measure local X offsets in a fixed box at each rear observation's body pose."""
    low, high = np.asarray(bounds).reshape(2, 3)
    if not np.all(high > low):
        raise ValueError("The patch box must have positive extents.")
    rows = []
    for mode in ("C_nominal", "D_candidate"):
        folder = output / mode
        data = json.loads((folder / "metrics.json").read_text(encoding="utf-8"))
        extrinsics = data["base_from_sensor"]
        track = np.loadtxt(folder / "trajectory.tum")
        poses = np.repeat(np.eye(4)[None], len(times), axis=0)
        poses[:, :3, :3] = Rotation.from_quat(track[:, 4:8]).as_matrix()
        poses[:, :3, 3] = track[:, 1:4]
        for pair in pairs:
            i, j = [int(np.argmin(abs(times - t))) for t in pair]
            if any(abs(times[k] - t) > .16 for k, t in zip((i, j), pair, strict=True)):
                raise ValueError("Requested patch pair is outside recorded scan times.")
            positions = []
            for side, k in [("front", i), ("rear", j)]:
                pose = np.linalg.inv(poses[j]) @ poses[k] @ np.asarray(extrinsics[side])
                with np.load(scans / f"{k:06d}.npz") as frame:
                    points = transform(pose, frame[side])
                inside = ((points > low) & (points < high)).all(axis=1)
                if inside.sum() < 50:
                    raise ValueError("Too few returns in patch for " + side)
                positions.append(np.median(points[inside, 0]))
            rows.append([mode, times[i], times[j], *positions, 100 * abs(positions[0] - positions[1])])
    with (output / "patch.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["mode", "front_s", "rear_s", "front_x_m", "rear_x_m", "difference_cm"])
        writer.writerows(rows)


def main():
    """Write one comparable row per mapping variant."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="Completed compare_mapping.py output directory.")
    parser.add_argument("--stop", nargs=2, type=float, required=True, action="append",
                        help="Stationary interval in bag-relative seconds, repeatable.")
    parser.add_argument("--scans", type=Path, help="Paired scan directory for the optional patch check.")
    parser.add_argument("--patch-pair", nargs=2, type=float, action="append", metavar=("FRONT_S", "REAR_S"))
    parser.add_argument("--box", nargs=6, type=float, help="Lower XYZ and upper XYZ bounds in meters.")
    args = parser.parse_args()
    options = (args.scans, args.patch_pair, args.box)
    if any(options) and not all(options):
        parser.error("Use --scans, --patch-pair and --box together.")
    with np.load(args.output / "index.npz") as index:
        stamps = index["stamps"]
        times = (stamps[:, 0] - index["start_ns"]) * 1e-9
    rows = [summarize(args.output / mode, stamps, times, args.stop)
            for mode in ("A_front", "B_rear", "C_nominal", "D_candidate")]
    if args.scans:
        with np.load(args.scans / "index.npz") as raw:
            if not np.array_equal(raw["stamps"], stamps):
                parser.error("The scans do not match this mapping experiment.")
        compare_patch(args.output, args.scans, times, args.patch_pair, args.box)
    with (args.output / "metrics.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f"Saved {len(rows)} mapping comparisons.")


if __name__ == "__main__":
    main()
