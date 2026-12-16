#!/usr/bin/env python3
"""Compare official pose trackers on a common recording of stationary objects."""

import argparse
import csv
import json
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from visual_grasping.configuration import TABLETOP_DIR
from visual_grasping.interfaces import Observation, TargetSelected
from visual_grasping.perception.target_tracking.runtime import TrackerProcess


def observations(path):
    """Yield the seed followed by full RGB-D frames in original capture order."""
    with np.load(path, allow_pickle=False) as data:
        keys = ("rgb", "depth_m", "stamp_ns", "planning_from_camera")
        intrinsics = data["intrinsics"]
        optical, planning = str(data["frame"]), str(data["planning_frame"])
        for rgb, depth, stamp, tf in zip(*(data[k] for k in keys), strict=True):
            yield Observation(rgb, depth, intrinsics, int(stamp), optical, planning, tf)


def infer(tracker, directory, name):
    """Process all camera frames, preserving upstream losses and timing each call."""
    with np.load(directory / "masks.npz", allow_pickle=False) as masks:
        target = TargetSelected(image_mask=masks[name])
    frames = observations(directory / "rgbd.npz")
    first = next(frames)
    start = time.perf_counter()
    seed = tracker.initialize(first, target)
    registration_ms = (time.perf_counter() - start) * 1000
    samples = []
    for obs in frames:
        start = time.perf_counter()
        estimate = tracker.update(obs)
        samples.append((obs.stamp_ns, estimate, (time.perf_counter() - start) * 1000,
                        tracker.last_status))
    return seed, registration_ms, samples


def absolute_rotation_deg(estimate, truth, symmetry):
    """Measure CAD orientation error after accounting for physical symmetry."""
    relative = truth[:3, :3].T @ estimate[:3, :3]
    if symmetry == "axial":
        return float(np.rad2deg(np.arccos(np.clip(relative[2, 2], -1, 1))))
    rotation = Rotation.from_matrix(relative)
    if symmetry == "cube":
        rotation = rotation.reduce(right=Rotation.create_group("O"))
    return float(np.rad2deg(rotation.magnitude()))


def score(directory, name, seed, samples, symmetry):
    """Evaluate rigid motion with a common anchor for a static object.

    Only the evaluator uses the first measured true center as the anchor.
    Model-free estimates have no absolute mesh origin. Their relative motion
    should keep this anchor fixed in the planning frame when the wrist moves.
    """
    with np.load(directory / "reference.npz", allow_pickle=False) as reference:
        truth = reference[name]
        stamps = reference["stamp_ns"]
        if not np.array_equal(stamps, [s[0] for s in samples]):
            raise ValueError("Reference timestamps differ from the recorded sweep.")
    anchor = truth[0, :3, 3]
    rows = []
    for (stamp, pose, ms, status), actual in zip(samples, truth, strict=True):
        center = actual[:3, 3]
        row = dict(trial=directory.name, stamp_ns=stamp, time_s=(stamp - int(stamps[0])) / 1e9,
                   valid=pose is not None, update_ms=ms,
                   state=status.state, mask_iou=status.mask_iou, mask_pixels=status.mask_pixels,
                   registration_attempted=status.registration_attempted,
                   registration_iou=status.registration_iou,
                   truth_motion_mm=1000 * np.linalg.norm(center - anchor))
        if pose is not None:
            delta = pose.motion_from(seed)
            moved = delta[:3, :3] @ anchor + delta[:3, 3]
            row["drift_mm"] = 1000 * np.linalg.norm(moved - center)
            row["rotation_deg"] = np.rad2deg(Rotation.from_matrix(delta[:3, :3]).magnitude())
            if pose.reference == "mesh":
                matrix = pose.planning_from_reference
                row["absolute_mm"] = 1000 * np.linalg.norm(matrix[:3, 3] - center)
                row["absolute_deg"] = absolute_rotation_deg(matrix, actual, symmetry)
        rows.append(row)
    return rows


def summarize(rows):
    """Report coverage separately from errors and keep failures in the denominator."""
    metrics = {
        "frames": len(rows), "reported": sum(r["valid"] for r in rows),
        "suspect_frames": sum(r["state"] == "suspect" for r in rows),
        "lost_frames": sum(r["state"] == "lost" for r in rows),
        "recoveries": sum(r["state"] == "recovered" for r in rows),
        "registration_attempts": sum(r["registration_attempted"] for r in rows),
        "successful_registrations": sum(r["registration_attempted"] and r["valid"] for r in rows),
        "within_5mm_10deg": sum(1 for r in rows if r["valid"] and r["drift_mm"] <= 5
                               and r["rotation_deg"] <= 10),
    }
    for key in ("drift_mm", "rotation_deg", "absolute_mm", "absolute_deg",
                "update_ms", "truth_motion_mm"):
        values = [r[key] for r in rows if key in r]
        if values:
            metrics[key] = dict(zip(("median", "p95", "max"),
                                    np.percentile(values, [50, 95, 100]).tolist()))
    return metrics


def save_trial(output, seed, samples, rows):
    """Save a timestamped SE(3) sequence and preserve losses as NaN matrices."""
    output.mkdir(parents=True)
    np.savez_compressed(
        output / "poses.npz", reference=seed.reference, frame=seed.frame,
        stamp_ns=[seed.stamp_ns, *[s[0] for s in samples]],
        planning_from_reference=[seed.planning_from_reference, *[
            pose.planning_from_reference if pose is not None else np.full((4, 4), np.nan)
            for _, pose, _, _ in samples
        ]],
    )
    fields = list(dict.fromkeys(k for r in rows for k in r))
    with (output / "frames.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def main():
    """Use the configured tracker in a dedicated environment and score each recording."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path,
                        default=Path("src/visual_grasping/config/wrist_tracking.yaml"))
    parser.add_argument("--scene", type=Path, help="Override the recorded scene's CAD source.")
    parser.add_argument("--recordings", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True, help="New result directory.")
    parser.add_argument("--tracker", choices=("foundationpose", "point2pose"))
    verification = parser.add_mutually_exclusive_group()
    verification.add_argument("--no-recovery", action="store_true",
                              help="Run FoundationPose without SAM 2 verification or recovery.")
    verification.add_argument("--min-iou", type=float,
                              help="Override the FoundationPose overlap threshold in (0, 1].")
    parser.add_argument("--target", help="Evaluate this object only. The default evaluates each mask.")
    parser.add_argument("--sweep", choices=("normal", "edge"), help="Restrict the set of recordings.")
    args = parser.parse_args()
    settings = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    method = args.tracker or settings["tracker"]
    if args.no_recovery or args.min_iou is not None:
        if method != "foundationpose":
            parser.error("--no-recovery and --min-iou only apply to FoundationPose.")
        if args.no_recovery:
            settings[method].setdefault("recovery", {})["enabled"] = False
        elif not 0 < args.min_iou <= 1:
            parser.error("--min-iou must be in (0, 1].")
        else:
            settings[method]["recovery"].update(enabled=True, min_iou=args.min_iou)
    manifest = json.loads((args.recordings / "configuration.json").read_text())
    variant = manifest.get("variant", "stock")
    scene = args.scene or TABLETOP_DIR / settings["scenes"][variant]["xml"]
    paths = sorted(args.recordings.glob(f"{args.sweep or '*'}/layout_*/rgbd.npz"))
    if not paths:
        parser.error("No wrist recordings found. Run record_tracking.py first.")
    with np.load(paths[0].with_name("masks.npz"), allow_pickle=False) as masks:
        names = [args.target] if args.target else masks.files
        if not set(names).issubset(masks.files):
            parser.error("The requested target has no seed mask.")
    args.output.mkdir(parents=True, exist_ok=False)
    report = {"tracker": method, "settings": settings[method], "trials": {}, "groups": {}}
    grouped = {}
    for name in names:
        with TrackerProcess(settings, name, scene, method) as tracker:
            for path in paths:
                directory = path.parent
                mode = directory.parent.name
                key = f"{mode}/{directory.name}/{name}"
                print(f"Tracking {key} with {method} ...", flush=True)
                seed, register_ms, samples = infer(tracker, directory, name)
                symmetry = settings["evaluation"]["symmetry"].get(name)
                rows = score(directory, name, seed, samples, symmetry)
                save_trial(args.output / key, seed, samples, rows)
                report["trials"][key] = {**summarize(rows), "registration_ms": register_ms}
                group = f"{mode}/{name}"
                grouped.setdefault(group, []).extend(rows)
                report["groups"][group] = summarize(grouped[group])
                (args.output / "summary.json").write_text(
                    json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
                print(json.dumps(report["trials"][key]), flush=True)


if __name__ == "__main__":
    main()
