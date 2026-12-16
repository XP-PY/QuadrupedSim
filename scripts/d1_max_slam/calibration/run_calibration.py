#!/usr/bin/env python3
"""Estimate the rear-to-front transform from planar motion and local floor planes."""

import argparse
import json
from pathlib import Path

from excalibur.calibration import HandEyeCalibrationBase
from excalibur.fitting.plane import plane_ransac
import motion3d as m3d
import numpy as np
from scipy.spatial.transform import Rotation

from common import BASE_FRONT, BASE_REAR, read_poses, transform


def fit_ground(scans, indices, side, base):
    """Fit a floor plane in one AIRY frame near the robot at matched instants."""
    rows = []
    for i in indices:
        with np.load(scans / f"{i:06d}.npz") as frame:
            points = frame[side]
        x, y, z = transform(base, points).T
        roi = (abs(x) < 2.5) & (abs(y) < 1.5) & (z > -.78) & (z < -.32)
        rows.append(points[roi][::5])
    cloud = np.concatenate(rows).astype(float)
    if len(cloud) < 100:
        raise ValueError(f"Too few floor points for {side}.")
    plane, indices = plane_ransac(cloud, 200, .025, normal_direction=base[2, :3])
    if plane is None or len(indices) < .5 * len(cloud) or plane.normal @ base[2, :3] < .94:
        raise ValueError(f"Unreliable ground plane for {side}.")
    return plane


def motions(poses, indices):
    """Convert individual KISS trajectories into relative motions for AX = XB."""
    delta = np.linalg.inv(poses[indices[:-1]]) @ poses[indices[1:]]
    return m3d.TransformContainer([m3d.MatrixTransform(m) for m in delta], has_poses=False)


def solve(scans, time, front, rear, start, end, ground_times, step=1.0):
    """Use Excalibur planar hand-eye calibration with independently observed ground."""
    if not (time[0] <= start < end <= time[-1] and 0 < step < end - start):
        raise ValueError("Check calibration interval and motion step against recorded times.")
    if not all(start <= t < end for t in ground_times):
        raise ValueError("Choose floor observations inside the estimation interval.")
    if step < np.min(np.diff(time)):
        raise ValueError("Motion step is shorter than the scan period.")
    samples = np.unique(np.searchsorted(time, np.arange(start, end, step)))
    samples = samples[time[samples] < end]
    floors = [np.argmin(abs(time - t)) for t in ground_times]
    if any(not start <= time[i] < end or abs(time[i] - t) > .16
           for i, t in zip(floors, ground_times, strict=True)):
        raise ValueError("Floor samples do not match the requested interval.")
    if len(samples) < 4:
        raise ValueError("Fewer than three motions available.")
    for trajectory in (front, rear):
        turn = Rotation.from_matrix(trajectory[samples[0], :3, :3].T @ trajectory[samples, :3, :3])
        if turn.magnitude().max() < np.deg2rad(15):
            raise ValueError("Not enough rotation for planar hand-eye calibration.")
    np.random.seed(42)
    ground = [fit_ground(scans, floors, side, base) for side, base in
              [("front", BASE_FRONT), ("rear", BASE_REAR)]]
    solver = HandEyeCalibrationBase.create("DualQuaternionQCQPPlanar")
    solver.set_plane_transforms(*(p.get_transform() for p in ground))
    solver.set_transforms(motions(front, samples), motions(rear, samples))
    result = solver.calibrate()
    if not result.success:
        raise RuntimeError(f"Hand-eye calibration failed: {result.message}")
    matrix = result.calib.asType(m3d.TransformType.kMatrix).getMatrix()
    if not np.isfinite(matrix).all():
        raise ValueError("Calibration produced a nonfinite transform.")
    return matrix, ground, samples, floors


def main():
    """Save a candidate in the front sensor frame for offline checks only."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scans", type=Path)
    parser.add_argument("poses", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--interval", nargs=2, type=float, required=True, metavar=("START", "END"))
    parser.add_argument("--ground", nargs="+", required=True, type=float, help="Stationary times in seconds.")
    parser.add_argument("--step", type=float, default=1.0, help="Motion sampling period in seconds.")
    args = parser.parse_args()
    time, front, rear = read_poses(args.scans, args.poses)
    start, end = args.interval
    with np.load(args.poses) as archive:
        split = int(archive["reset_index"])
        origin = int(archive["start_ns"])
    if split >= 0 and np.searchsorted(time, start) < split < np.searchsorted(time, end):
        parser.error("The fit would span an odometry reset.")
    matrix, ground, samples, floors = solve(
        args.scans, time, front, rear, start, end, args.ground, args.step)
    result = {
        "method": "Excalibur DualQuaternionQCQPPlanar",
        "target": "rslidar_head", "source": "rslidar_tail",
        "T_front_rear": matrix.tolist(), "status": "offline_candidate",
        "bag_start_ns": origin, "interval_s": args.interval,
        "step_s": args.step, "motion_count": len(samples) - 1,
        "ground_times_s": time[floors].tolist(),
        "floor_planes": [{"normal": p.normal.tolist(), "distance_m": p.distance} for p in ground],
    }
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(f"Rear to front, translation in meters:\n{matrix}")


if __name__ == "__main__":
    main()
