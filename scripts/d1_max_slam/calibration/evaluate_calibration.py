#!/usr/bin/env python3
"""Check an offline rear-to-front candidate against disjoint stopped revisits."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from common import NOMINAL, read_candidate, read_poses, transform


def cloud(scans, index, side):
    """Use the same finite sensor-range interval for both transforms."""
    with np.load(scans / f"{index:06d}.npz") as pair:
        points = pair[side]
    ranges = np.linalg.norm(points, axis=1)
    return points[(ranges > .8) & (ranges < 18.)]


def distances(target, source, matrix):
    """Measure both transforms on exactly the same nominally overlapping returns."""
    tree = cKDTree(target)
    nominal = tree.query(transform(NOMINAL, source))[0]
    mask = nominal < .35
    if not mask.any():
        raise ValueError("No common surface under the nominal distance gate.")
    trial = tree.query(transform(matrix, source[mask]))[0]
    return {
        "overlap_fraction": float(mask.mean()), "evaluated_points": int(mask.sum()),
        "nominal_p50_cm": float(100 * np.median(nominal[mask])),
        "candidate_p50_cm": float(100 * np.median(trial)),
        "nominal_p90_cm": float(100 * np.percentile(nominal[mask], 90)),
        "candidate_p90_cm": float(100 * np.percentile(trial, 90)),
    }


def motion_errors(front, rear, matrix):
    """Summarize translation and rotation errors of AX = XB on consecutive motions."""
    a = np.linalg.inv(front[:-1]) @ front[1:]
    b = np.linalg.inv(rear[:-1]) @ rear[1:]
    delta = np.linalg.inv(a @ matrix) @ (matrix @ b)
    return {
        "p50_cm": float(np.median(np.linalg.norm(delta[:, :3, 3], axis=1)) * 100),
        "p90_cm": float(np.percentile(np.linalg.norm(delta[:, :3, 3], axis=1), 90) * 100),
        "p90_deg": float(np.rad2deg(np.percentile(
            Rotation.from_matrix(delta[:, :3, :3]).magnitude(), 90))),
    }


def main():
    """Check only unseen intervals, using front and rear odometry separately."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scans", type=Path)
    parser.add_argument("poses", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--interval", nargs=2, type=float, required=True, metavar=("START", "END"))
    parser.add_argument("--revisit", nargs=2, type=float, action="append", required=True,
                        metavar=("FRONT_S", "REAR_S"), help="Matched views of the same surface.")
    args = parser.parse_args()
    time, front, rear = read_poses(args.scans, args.poses)
    matrix, candidate = read_candidate(args.candidate)
    fit_start, fit_end = candidate["interval_s"]
    start, end = args.interval
    if not time[0] <= start < end <= time[-1]:
        parser.error("Check the holdout interval against the recorded times.")
    with np.load(args.poses) as archive:
        split = int(archive["reset_index"])
        same_bag = int(archive["start_ns"]) == candidate["bag_start_ns"]
    if same_bag and max(start, fit_start) < min(end, fit_end):
        parser.error("Use a holdout interval disjoint from the fit.")
    if split >= 0 and np.searchsorted(time, start) < split < np.searchsorted(time, end):
        parser.error("Validation must not cross an odometry reset.")
    if same_bag and (split < 0 or (np.searchsorted(time, start) < split)
                     == (np.searchsorted(time, fit_start) < split)):
        parser.error("Restart both odometers between fit and validation using --reset-at.")
    rows = []
    for pair in args.revisit:
        i, j = [int(np.argmin(abs(time - t))) for t in pair]
        if any(not start <= time[k] < end or abs(time[k] - t) > .16
               for k, t in zip((i, j), pair, strict=True)):
            parser.error("Each revisit must be inside the holdout and close to a recorded pair.")
        f = cloud(args.scans, i, "front")
        r = cloud(args.scans, j, "rear")
        # Each independent odometer transports one scan to the other's acquisition pose.
        targets = {
            "front": (transform(np.linalg.inv(front[j]) @ front[i], f), r),
            "rear": (f, transform(np.linalg.inv(rear[i]) @ rear[j], r)),
        }
        for anchor, (target, source) in targets.items():
            rows.append({"anchor": anchor, "front_s": time[i], "rear_s": time[j],
                         **distances(target, source, matrix)})
    indices = np.unique(np.searchsorted(time, np.arange(start, end, 1.)))
    indices = indices[time[indices] < end]
    if len(indices) < 2:
        parser.error("Validation needs at least two one-second samples.")
    summary = {"interval_s": [start, end], "same_bag": same_bag,
               "motion_errors": {}, "revisits": {}}
    for name, pose in [("nominal", NOMINAL), ("candidate", matrix)]:
        summary["motion_errors"][name] = motion_errors(front[indices], rear[indices], pose)
    for anchor in ("front", "rear"):
        subset = [row for row in rows if row["anchor"] == anchor]
        summary["revisits"][anchor] = {
            "pairs": len(subset),
            "p50_improved": sum(r["candidate_p50_cm"] < r["nominal_p50_cm"] for r in subset),
            **{key: float(np.median([r[key] for r in subset])) for key in subset[0]
               if key.endswith("_cm") or key == "overlap_fraction"},
        }
    args.output.mkdir(parents=True, exist_ok=False)
    with (args.output / "revisits.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    text = json.dumps(summary, indent=2, allow_nan=False)
    (args.output / "validation.json").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
