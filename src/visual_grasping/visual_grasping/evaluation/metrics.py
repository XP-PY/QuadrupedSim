"""Compute per-attempt diagnostics independently of the planner and controller."""

from hashlib import sha256
import json
import math

import numpy as np
from scipy.spatial.transform import Rotation


def digest(data):
    """Identify an exact JSON value independently of key order."""
    return sha256(json.dumps(data, sort_keys=True, allow_nan=False).encode()).hexdigest()


def mask_metrics(predicted, truth):
    """Score a single raw image prediction against the visible instance mask.

    A missed visible target has zero IoU. A fully hidden target is reported
    separately and has no defined IoU.
    """
    visible = int(np.count_nonzero(truth))
    if predicted.size and predicted.shape != truth.shape:
        raise ValueError("Prediction and reference masks must have the same shape.")
    common = int(np.count_nonzero(predicted & truth)) if predicted.size else 0
    union = visible + int(np.count_nonzero(predicted)) - common
    iou = common / union if visible else None
    return {"visible_pixels": visible, "mask_iou": iou,
            "mask_pass": iou is not None and iou >= 0.5}


def wilson(successes, count):
    """Return the 95% Wilson interval for one binomial proportion, or None."""
    if not 0 <= successes <= count:
        raise ValueError("Invalid binomial counts.")
    if not count:
        return None
    z = 1.959963984540054
    p = successes / count
    center = p + z * z / (2 * count)
    half = z * math.sqrt((p * (1 - p) + z * z / (4 * count)) / count)
    scale = 1 + z * z / count
    return [max(0., (center - half) / scale), min(1., (center + half) / scale)]


def nearest_index(times, seconds):
    """Find the nearest telemetry sample, including across simulation clock resets."""
    return int(np.argmin(np.abs(np.asarray(times) - seconds)))


def reference_pose(trace, stamp_ns):
    """Read a time-aligned base-frame pose from [s, x, y, z, w, x, y, z] rows."""
    stamp = stamp_ns * 1e-9
    row = trace[nearest_index(trace[:, 0], stamp)]
    if abs(row[0] - stamp) > 0.05:
        return None
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_quat(row[[5, 6, 7, 4]]).as_matrix()
    pose[:3, 3] = row[1:4]
    return pose


def pose_error(estimate, actual, symmetry=None):
    """Return position error in mm and symmetry-aware angular error in degrees."""
    delta = actual[:3, :3].T @ estimate[:3, :3]
    if symmetry == "axial":
        angle = np.arccos(np.clip(delta[2, 2], -1, 1))
    else:
        rotation = Rotation.from_matrix(delta)
        if symmetry == "cube":
            rotation = rotation.reduce(right=Rotation.create_group("O"))
        angle = rotation.magnitude()
    return float(1000 * np.linalg.norm(estimate[:3, 3] - actual[:3, 3])), float(np.rad2deg(angle))


def diagnostics(task, path, target, symmetry=None):
    """Compare registration and relative tracking to evaluator-only poses.

    Point2Pose reports motion relative to the first observation. Apply this
    motion to the initial true pose only for scoring. Do not assign zero
    errors to unavailable, stale, or unaligned estimates.
    """
    samples = task.get("tracking", {}).get("samples", [])
    metrics = {k: task.get(k) for k in ("selection_seconds", "planning_attempts", "foreground_rejections")}
    metrics.update({f"seconds_{key}": seconds for key, seconds in task.get("stage_seconds", {}).items()})
    metrics["tracking_valid"] = sum("motion_from_seed" in r for r in samples)
    metrics["rejected_options"] = len(task.get("rejected_candidates", []))
    metrics["planned"] = "candidate" in task
    metrics["reselection_count"] = len(task.get("reselections", []))
    if samples:
        metrics["tracking_latency_ms"] = float(np.median([s["age_s"] for s in samples]) * 1000)
    if not path.exists() or not task.get("capture_ns"):
        return metrics
    with np.load(path, allow_pickle=False) as reference:
        trace = reference[target]
        arm = reference["arm"]
    if len(arm) > 1:
        metrics["joint_path_rad"] = float(np.linalg.norm(np.diff(arm[:, 1:7], axis=0), axis=1).sum())
    stamp = task.get("closure_tcp_ns")
    if (stamp and abs(stamp - task["gripper_closed_ns"]) <= 50_000_000
            and "preset" in task and "initial_tcp" in task.get("candidate", {})):
        actual = reference_pose(trace, stamp)
        if actual is not None:
            # Recover the selected library grasp in object coordinates, including reselections.
            seed = np.asarray(task["preset"]["planning_from_object"])
            object_from_tcp = np.linalg.solve(seed, task["candidate"]["initial_tcp"])
            metrics["closure_tcp_mm"], metrics["closure_tcp_deg"] = pose_error(
                np.asarray(task["closure_tcp"]), actual @ object_from_tcp)
    initial = reference_pose(trace, task["capture_ns"])
    if initial is None:
        return metrics
    if "preset" in task:
        raw = np.asarray(task["preset"]["raw_planning_from_object"])
        metrics["registration_mm"], metrics["registration_deg"] = pose_error(raw, initial, symmetry)
    errors = []
    for sample in samples:
        if "motion_from_seed" not in sample:
            continue
        actual = reference_pose(trace, sample["stamp_ns"])
        if actual is not None:
            estimate = np.asarray(sample["motion_from_seed"]) @ initial
            errors.append(pose_error(estimate, actual, symmetry))
    metrics["tracking_scored"] = len(errors)
    if errors:
        metrics["tracking_mm"], metrics["tracking_deg"] = np.median(errors, axis=0).tolist()
    return metrics
