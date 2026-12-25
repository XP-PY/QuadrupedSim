#!/usr/bin/env python3
"""Replay and score HKU FAST-LIO2 parameter sets on the dog_floors route."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
import yaml
from score_stairwell import (
    motion_labels,
    read_pcd,
    reference_poses,
    score_run,
    trajectory,
)


def voxels(size):
    """Set both scan and local map leaf sizes in meters."""
    return {"filter_size_surf": size, "filter_size_map": size}


CASES = {
    "baseline": {},
    "v40": voxels(0.4),
    "v30": voxels(0.3),
    "v20": voxels(0.2),
    "iter5": {"max_iteration": 5},
    "pick2": {"point_filter_num": 2},
    "gyro03": {"mapping.gyr_cov": 0.03},
    "gyro01": {"mapping.gyr_cov": 0.01},
    "acc03": {"mapping.acc_cov": 0.03},
    "acc01": {"mapping.acc_cov": 0.01},
    "surf20": {"filter_size_surf": 0.2},
    "map20": {"filter_size_map": 0.2},
    "s30m20": {"filter_size_surf": 0.3, "filter_size_map": 0.2},
    "s20m30": {"filter_size_surf": 0.2, "filter_size_map": 0.3},
    "v25": voxels(0.25),
    "v15": voxels(0.15),
    "v20_iter5": {**voxels(0.2), "max_iteration": 5},
    "v20_pick2": {**voxels(0.2), "point_filter_num": 2},
    "v20_gyro03": {**voxels(0.2), "mapping.gyr_cov": 0.03},
    "v20_acc03": {**voxels(0.2), "mapping.acc_cov": 0.03},
    "v20_imu03": {**voxels(0.2), "mapping.gyr_cov": 0.03, "mapping.acc_cov": 0.03},
}


def floor_profiles(folder, level, body, *, display=False):
    """Fit raw corridor floor points on each pass before any display voxelization."""
    raw = read_pcd(folder / "map.pcd")
    stamps, counts = np.loadtxt(folder / "scans.txt").T
    edges = np.r_[0, counts.cumsum()].astype(int)
    if edges[-1] != len(raw):
        raise ValueError("The registered scan index does not match the map.")
    profiles = {}
    for name, start, stop in (("out", 104, 124), ("back", 132, 152)):
        parts = []
        for i in np.flatnonzero((stamps > start) & (stamps < stop)):
            t = round(stamps[i] * 10) * 100_000_000
            xyz = level.apply(raw[edges[i] : edges[i + 1]])
            x, y, z = (xyz - body[t][0]).T
            # Select near-field returns below the chassis to exclude the slab underside.
            keep = (
                (abs(x) > 1)
                & (abs(x) < 5)
                & (abs(y) < 0.68)
                & (z > -0.81)
                & (z < -0.29)
                & (xyz[:, 0] > 2)
                & (xyz[:, 0] < 17)
            )
            parts.append(xyz[keep])
        x, _, z = np.concatenate(parts).T
        use = np.ones(len(x), dtype=bool)
        for _ in range(4):
            if use.sum() < 100 or np.ptp(x[use]) < 10:
                raise ValueError(f"Insufficient corridor coverage for {name}.")
            fit = np.polyfit(x[use], z[use], 1)
            use = abs(z - np.polyval(fit, x)) < 0.08
        profiles[name] = {
            "deg": float(np.degrees(np.arctan(fit[0]))),
            "rise_15m": float(15 * fit[0]),
            "intercept_m": float(fit[1]),
            "points": len(x),
            "inliers": int(use.sum()),
        }
        if display:
            # Plot points from both sides of the residual cutoff, in millimeters.
            subset = np.linspace(0, len(x) - 1, 1500, dtype=int)
            profiles[name]["xz"] = (
                np.rint(np.column_stack((x[subset], z[subset])) * 1000)
                .astype(int)
                .tolist()
            )
    return profiles


def check_stream(stats, case):
    """Exclude failed runs and input or output gaps from the ranking."""
    expected = {
        "scans": 2286,
        "imu": 45720,
        "poses": 2283,
        "clouds": 2283,
        "sampled_frames": 229,
        "exit": 0,
    }
    if any(stats[k] != v for k, v in expected.items()) or any(
        stats[k] for k in ("missing_scan_s", "missing_imu_s", "missing_odom_s")
    ):
        raise ValueError(
            f"Incomplete trial {case}. Inspect metrics.json before retrying."
        )


def score(root, case):
    """Score a complete run and store the floor profiles used for comparison."""
    reference = root / "reference"
    folder = root / "hku_cap" / f"run_{case}"
    truth = reference_poses(reference)
    ref = (
        np.floor(read_pcd(reference / "reference.pcd").astype(float) / 0.1) + 0.5
    ) * 0.1
    metrics, body = score_run(folder, truth, motion_labels(truth), ref)
    check_stream(metrics["runtime"], case)
    level, _ = trajectory(folder, truth, reference / "extrinsics.yaml")
    profiles = floor_profiles(folder, level, body)
    (folder / "floor.json").write_text(json.dumps(profiles, indent=2) + "\n")
    return summary_row(folder)


def summary_row(folder):
    """Read one verified run and its effective ROS parameters for the comparison."""
    metrics = json.loads((folder / "metrics.json").read_text())
    profiles = json.loads((folder / "floor.json").read_text())
    cfg = yaml.safe_load((folder / "fast_lio.yaml").read_text())["/**"][
        "ros__parameters"
    ]
    pose, cloud, stats = (metrics[k] for k in ("trajectory", "cloud", "runtime"))
    check_stream(stats, folder.name)
    return {
        "case": folder.name[4:],
        "mode": stats["playback"],
        "surf": cfg["filter_size_surf"],
        "map": cfg["filter_size_map"],
        "iterations": cfg["max_iteration"],
        "stride": cfg["point_filter_num"],
        "gyro": cfg["mapping"]["gyr_cov"],
        "acc": cfg["mapping"]["acc_cov"],
        "out_deg": profiles["out"]["deg"],
        "back_deg": profiles["back"]["deg"],
        "grid_deg": cloud["geometry"][2]["slope_deg"],
        "rmse_m": pose["rmse_m"],
        "z_m": pose["z_rmse_m"],
        "max_m": pose["max_m"],
        "end_m": pose["last_m"],
        "ate_m": pose["ate_rmse_m"],
        "angle_deg": pose["angle_deg"],
        "floor12_m": metrics["corridor"]["spacing_m"][0],
        "floor23_m": metrics["corridor"]["spacing_m"][1],
        "f20": cloud["scores"][1]["f_score"],
        "stairs10": cloud["stairs"][0]["f_score"],
        "response_p95_ms": stats["response_ms"]["p95"],
        "cpu_pct": stats["cpu_pct"],
        "peak_mib": stats["peak_mib"],
    }


def second_floor_slope(folder, level, body):
    """Weight each meter equally on floor two, where most returns are distant."""
    raw = read_pcd(folder / "map.pcd")
    stamps, counts = np.loadtxt(folder / "scans.txt").T
    edges = np.r_[0, counts.cumsum()].astype(int)
    parts = []
    for i in np.flatnonzero((stamps > 46) & (stamps < 81)):
        t = round(stamps[i] * 10) * 100_000_000
        xyz = level.apply(raw[edges[i] : edges[i + 1]])
        x, y, z = xyz.T
        dz = z - body[t][0][2]
        parts.append(
            xyz[(x > 2) & (x < 17) & (abs(y) < 0.65) & (dz > -1.2) & (dz < -0.12)]
        )
    x, _, z = np.concatenate(parts).T
    stations = np.arange(2, 17)
    bins = [z[(x >= k) & (x < k + 1)] for k in stations]
    if min(map(len, bins)) < 10:
        return None
    slope = np.polyfit(stations, [np.median(heights) for heights in bins], 1)[0]
    return float(np.degrees(np.arctan(slope)))


def report(root):
    """Write one CSV per acquisition and a self-contained comparison across seeds."""
    data = {}
    for directory in sorted(root.glob("seed[0-9]*")):
        paths = sorted(directory.glob("hku_cap/run_*/floor.json"))
        if not paths:
            continue
        truth = reference_poses(directory / "reference")
        rows = []
        runs = {}
        for path in paths:
            folder = path.parent
            row = summary_row(folder)
            level, body = trajectory(
                folder, truth, directory / "reference/extrinsics.yaml"
            )
            row["floor2_median_deg"] = second_floor_slope(folder, level, body)
            rows.append(row)
            profiles = floor_profiles(folder, level, body, display=True)
            errors = np.genfromtxt(folder / "errors.csv", delimiter=",", names=True)
            z = errors["dz_m"][3:]
            if not np.isfinite(z).all():
                raise ValueError(f"Incomplete height track for {folder}.")
            runs[row["case"]] = {
                **row,
                **profiles,
                "z": np.rint(z * 1000).astype(int).tolist(),
            }
        with (directory / "summary.csv").open("w") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        data[directory.name] = runs
    if not data:
        raise ValueError("No scored trials under seed directories.")
    template = Path(__file__).with_name("stairwell_tuning.html").read_text()
    payload = json.dumps(data, allow_nan=False, separators=(",", ":")).replace(
        "<", "\\u003c"
    )
    (root / "index.html").write_text(template.replace("__TUNING_DATA__", payload))


def main():
    """Run one case in a fresh ROS process, or collect completed trials offline."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "root", type=Path, help="Prepared seed directory, or its parent for the report."
    )
    parser.add_argument(
        "--case", choices=CASES, help="Omit to generate the HTML report and CSV files."
    )
    parser.add_argument(
        "--trace", type=Path, help="Compiled stairwell_trace.so for replay."
    )
    parser.add_argument(
        "--realtime",
        action="store_true",
        help="Replay at 1x for timing and confirmation.",
    )
    args = parser.parse_args()
    root = args.root.resolve()
    if args.case is None:
        report(root)
        return

    import rclpy
    from benchmark_stairwell import run

    if not args.trace or not args.trace.is_file():
        parser.error("Replay requires --trace.")
    name = args.case + ("_1x" if args.realtime else "")
    rclpy.init(args=[])
    try:
        run(
            root,
            name,
            args.trace.resolve(),
            settings=CASES[args.case],
            step=not args.realtime,
        )
    finally:
        rclpy.try_shutdown()
    print(json.dumps(score(root, name), indent=2))


if __name__ == "__main__":
    main()
