#!/usr/bin/env python3
"""Compare monitored travel and axial symmetry on repeated, frozen preset trials."""

import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from visual_grasping.evaluation.metrics import pose_error, reference_pose
from visual_grasping.evaluation.protocol import load_protocol, scene_path
from visual_grasping.evaluation.replay import viewer
from visual_grasping.evaluation.reporting import group, write_rows
from visual_grasping.perception.target_tracking import TargetPose
from visual_grasping.perception.target_tracking.symmetry import equivalent_pose
from visual_grasping.planning_execution.candidate_checks import foreground_clear, lowest_finger_z, offset
from visual_grasping.tool_geometry import tool_dimensions


def camera_measurement(review, state, name, stamp, intrinsics):
    """Project the simulated CAD origin using measured arm joints for offline scoring only."""
    review.restore(state, stamp / 1e9)
    camera = review.data.cam("wrist_camera")
    transform = np.eye(4)
    transform[:3, :3] = camera.xmat.reshape(3, 3) @ np.diag([1, -1, -1])
    transform[:3, 3] = camera.xpos
    target = reference_pose(state[name], stamp)
    if target is None:
        raise ValueError("No object measurement aligned with the camera.")
    xyz = transform[:3, :3].T @ (target[:3, 3] - camera.xpos)
    if xyz[2] <= 0:
        raise ValueError("The target is behind the camera.")
    pixel = intrinsics @ xyz
    return transform, pixel[:2] / pixel[2]


def motion_rows(review, directory, row, task, axial, support, tool):
    """Measure camera steps and optionally remove only the spin of a recorded raw track.

    The counterfactual branch reuses the original TCP and every original exposure.
    It cannot predict later execution after changing the grasp or interrupting travel.
    """
    tracking = task["tracking"]
    opening = task["candidate"]["opening_m"]
    approach = task["candidate"]["approach_m"]
    tcp = np.asarray(tracking["seed_tcp"])
    seed = TargetPose(task["capture_ns"], "base", "mesh", np.asarray(task["preset"]["planning_from_object"]))
    with np.load(directory / "reference.npz") as archive:
        state = dict(archive)
    with np.load(directory / "observation.npz") as archive:
        intrinsics = archive["intrinsics"]
        background = archive["scene_points_m"]
    row["initial_clearance_mm"] = 1000 * (lowest_finger_z(tcp, opening, tool) - support)
    previous = None
    for sample in tracking["samples"]:
        stamp = sample["stamp_ns"]
        camera, pixel = camera_measurement(review, state, row["target"], stamp, intrinsics)
        item = dict(run=row["run"], target=row["target"], stamp_ns=stamp, phase=sample["phase"],
                    state=sample["state"], age_ms=1000 * sample["age_s"], inference_ms=1000 * sample["inference_s"])
        if previous is not None:
            old_stamp, old_camera, old_pixel = previous
            item["gap_ms"] = (stamp - old_stamp) / 1e6
            item["step_mm"], item["step_deg"] = pose_error(camera, old_camera)
            item["shift_px"] = float(np.linalg.norm(pixel - old_pixel))
        previous = stamp, camera, pixel
        if "motion_from_seed" in sample:
            item.update(tcp_mm=1000 * sample["translation_m"], tcp_deg=sample["rotation_deg"])
            if sample["phase"] in ("preplan", "pregrasp"):
                corrected = np.asarray(sample["motion_from_seed"]) @ tcp
                pregrasp = offset(corrected, -approach * corrected[:3, 2])
                item["clearance_mm"] = 1000 * (lowest_finger_z(corrected, opening, tool) - support)
                item["foreground_clear"] = foreground_clear(background, corrected, pregrasp, tool, support, opening)
            if axial and not task["preset"].get("symmetry"):
                raw = np.asarray(sample["motion_from_seed"]) @ seed.planning_from_reference
                pose = TargetPose(stamp, seed.frame, "mesh", raw)
                delta = equivalent_pose(pose, "axial", seed).motion_from(seed)
                item["locked_axial_mm"], item["locked_axial_deg"] = pose_error(delta @ tcp, tcp)
        yield item


def measure(folder, row, axial):
    """Preserve selection or planning failures and score only captured samples."""
    directory = folder / row["directory"]
    config = yaml.safe_load((directory.parents[1] / "pipeline.yaml").read_text(encoding="utf-8"))
    row["run"] = folder.name
    if row["status"] != "scored":
        return []
    task = json.loads((directory / "result.json").read_text(encoding="utf-8"))
    scale = config["staged_closed_loop"].get("approach_scale", config["moveit"]["velocity_scale"])
    row.update(approach_scale=scale, preset_symmetry=task.get("preset", {}).get("symmetry"))
    if not task.get("tracking", {}).get("samples"):
        return []
    path = scene_path(load_protocol(row["scene"]), row["layout"])
    if sha256(path.read_bytes()).hexdigest() != row["scene_sha256"]:
        raise ValueError(f"Scene XML changed for {folder}.")
    with viewer(path) as review:
        tool = tool_dimensions(ET.parse(path).getroot())
        samples = list(motion_rows(review, directory, row, task, axial, config["scene"]["support_z_m"], tool))
    checked = [s["clearance_mm"] for s in samples if "clearance_mm" in s]
    if checked:
        row["min_clearance_mm"] = min(checked)
    # Include the transition into and out of travel. The seed wait is outside this window.
    for key in ("gap_ms", "step_mm", "step_deg", "shift_px", "tcp_mm", "tcp_deg", "locked_axial_mm", "locked_axial_deg"):
        values = [s[key] for s in samples if key in s]
        if values:
            row["peak_" + key] = max(values)
    moving = [s for s in samples if s["phase"] == "moving" and "gap_ms" in s]
    if moving:
        row["moving_gap_ms"] = float(np.median([s["gap_ms"] for s in moving]))
        row["moving_inference_ms"] = float(np.median([s["inference_ms"] for s in moving]))
    return samples


def main():
    """Write per-run metrics and exposure records for one benchmark directory per run."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=Path, required=True, help="Parent of single-target benchmark directories.")
    parser.add_argument("--axial-targets", nargs="+", default=[], help="Objects eligible for locked-TCP axial replay.")
    args = parser.parse_args()
    trials, frames = [], []
    for path in sorted(args.runs.glob("*/summary.csv")):
        with path.open(encoding="utf-8") as stream:
            row, = csv.DictReader(stream)
        if row["route"] != "preset" or row["strategy"] != "staged_closed_loop" or row["mode"] != "targeted":
            raise ValueError(f"Expected one targeted staged preset run in {path}.")
        frames.extend(measure(path.parent, row, row["target"] in args.axial_targets))
        trials.append(row)
    if not trials:
        parser.error("No benchmark summaries found.")
    for name, rows in group(trials, "target").items():
        for field in ("case_id", "cad", "library_sha256"):
            if len({r[field] for r in rows if r.get(field)}) > 1:
                raise ValueError(f"Unmatched {field} values for {name}.")
        print(f"{name}: {sum(r['success'] == 'True' for r in rows)}/{len(rows)} complete.")
    write_rows(args.runs / "approach.csv", trials)
    write_rows(args.runs / "exposures.csv", frames)


if __name__ == "__main__":
    main()
