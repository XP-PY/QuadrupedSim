"""Score uninterrupted M3T on reconstructed wrist frames from static benchmark trials."""

import argparse
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import yaml

from visual_grasping.evaluation.metrics import pose_error, reference_pose
from visual_grasping.evaluation.protocol import load_protocol, scene_path
from visual_grasping.evaluation.replay import viewer
from visual_grasping.evaluation.reporting import write_rows
from visual_grasping.interfaces import Observation
from visual_grasping.perception.target_tracking import TargetPose
from visual_grasping.perception.target_tracking.foundationpose import load_mesh, uv_mesh
from visual_grasping.perception.target_tracking.m3t import M3TStream
from visual_grasping.perception.target_tracking.symmetry import equivalent_pose
from visual_grasping.sensors.gemini305 import Gemini305


def replay(path, sensor):
    """Keep the original registration and replay all captures without a pose reset.

    The renderer uses measured joints and object states to reconstruct images.
    Only the recorded seed, images, camera intrinsics and wrist poses enter M3T.
    Original mask checks are annotations for comparison, never inputs to tracking.
    """
    case = json.loads(path.read_text(encoding="utf-8"))
    task = case["task"]
    tracking = task["tracking"]
    if (tracking["backend"] != "m3t" or case["condition"] != "static"
            or case["camera_model"] != "gemini305" or tracking["seed_stamp_ns"] != task["capture_ns"]):
        raise ValueError(f"Expected a static M3T trial with the original Gemini 305 seed: {path}")
    scene = scene_path(load_protocol(case["metrics"]["scene"]), case["layout"])
    if sha256(scene.read_bytes()).hexdigest() != case["scene_sha256"]:
        raise ValueError(f"Scene changed since capture: {scene}")
    settings = yaml.safe_load((path.parents[2] / "tracking.yaml").read_text(encoding="utf-8"))
    spec = settings["foundationpose"]["meshes"][tracking["mesh"]]
    mesh = uv_mesh(spec["uv_path"]) if "uv_path" in spec else load_mesh(spec, scene)
    stream = M3TStream(settings["m3t"], mesh)
    with np.load(path.with_name("observation.npz")) as obs:
        first = Observation(obs["rgb"], obs["depth_m"], obs["intrinsics"], int(obs["stamp_ns"]),
                            str(obs["frame"]), str(obs["planning_frame"]), obs["planning_from_camera"])
    with np.load(path.with_name("reference.npz")) as reference:
        state = dict(reference)
    target = case["target"]
    preset = task["preset"]
    raw = np.asarray(preset["raw_planning_from_object"])
    anchor = TargetPose(first.stamp_ns, first.planning_frame, "mesh", np.asarray(preset["planning_from_object"]))
    stream.step(first, raw)
    camera = Gemini305(sensor)
    initial = reference_pose(state[target], first.stamp_ns)
    if initial is None:
        raise ValueError(f"Missing seed ground truth: {path}")
    with viewer(scene) as review:
        review.restore(state, first.stamp_ns / 1e9)
        mm, deg = pose_error(review.observation().planning_from_camera, first.planning_from_camera)
        if mm > 2 or deg > 0.5:
            raise ValueError(f"Recorded wrist pose disagrees with the initial view: {path}")
        for sample in tracking["samples"]:
            stamp = sample["stamp_ns"]
            review.restore(state, stamp / 1e9)
            image = review.observation()
            depth = camera.depth_mm(image.depth_m, first.intrinsics).astype(np.float32) / 1000
            measurement = stream.step(replace(image, stamp_ns=stamp, depth_m=depth, intrinsics=first.intrinsics))
            actual = reference_pose(state[target], stamp)
            if actual is None:
                raise ValueError(f"Missing target pose at {stamp}.")
            pose = TargetPose(stamp, first.planning_frame, "mesh", measurement)
            motion = equivalent_pose(pose, preset.get("symmetry"), anchor).motion_from(anchor)
            tcp = next((event["seed_tcp"] for event in task.get("reselections", [])
                        if stamp <= event["stamp_ns"]), tracking["seed_tcp"])
            tcp_error = pose_error(motion @ tcp, actual @ np.linalg.inv(initial) @ tcp)
            drift = pose_error(measurement @ np.linalg.inv(raw) @ initial, actual)
            absolute = pose_error(measurement, actual)
            yield dict(target=target, case_id=case["case_id"], stamp_ns=stamp, phase=sample["phase"],
                       original_state=sample["state"], original_iou=sample["mask_iou"],
                       original_retry=sample["registration_attempted"],
                       original_withheld="motion_from_seed" not in sample, original_stale=sample["stale"],
                       visible_pixels=int(review.masks()[target].sum()), raw_drift_mm=drift[0],
                       raw_drift_deg=drift[1], raw_pose_mm=absolute[0], raw_pose_deg=absolute[1],
                       tcp_mm=tcp_error[0], tcp_deg=tcp_error[1])


def main():
    """Write per-exposure diagnostics for one targeted M3T batch."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="Directory containing one targeted job per object.")
    parser.add_argument("--output", required=True, type=Path, help="Destination CSV file.")
    args = parser.parse_args()
    sensor = yaml.safe_load(Path("src/visual_grasping/config/gemini305.yaml").read_text(encoding="utf-8"))
    rows = []
    for path in sorted(args.root.glob("*/*/*/trial_*/evaluation.json")):
        print(f"Replaying {path.parent}", flush=True)
        rows.extend(replay(path, sensor["gemini305"]))
    if not rows:
        parser.error("No M3T tracking samples found.")
    write_rows(args.output, rows)
    print(f"Replayed {len(rows)} exposures.")


if __name__ == "__main__":
    main()
