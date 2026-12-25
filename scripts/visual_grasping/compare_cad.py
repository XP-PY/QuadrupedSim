#!/usr/bin/env python3
"""Compare FoundationPose with STL, uniform UV and textured UV meshes on fixed RGB-D inputs."""

import argparse
import csv
from dataclasses import asdict, replace
from functools import lru_cache
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from scripts.objects.prepare import prepare_uv
from visual_grasping.configuration import load_config
from visual_grasping.evaluation.fixtures import load_suite
from visual_grasping.evaluation.matrix import datasets
from visual_grasping.evaluation.metrics import pose_error, reference_pose
from visual_grasping.evaluation.modules import CONFIG, geometry_probe
from visual_grasping.evaluation.protocol import load_protocol, mesh_key, scene_path
from visual_grasping.evaluation.replay import viewer
from visual_grasping.evaluation.reporting import group, write_json, write_rows
from visual_grasping.interfaces import Observation, TargetSelected
from visual_grasping.perception.grasp_generation.preset import Preset
from visual_grasping.perception.scene_obstacles import tabletop_target
from visual_grasping.perception.target_tracking import TargetPose
from visual_grasping.perception.target_tracking.symmetry import equivalent_pose
from visual_grasping.planning_execution.candidate_checks import lowest_finger_z
from visual_grasping.sensors.gemini305 import Gemini305
from visual_grasping.tool_geometry import library_directory, tool_dimensions


def recorded_cases(root, targets):
    """Read archived simulation inputs, excluding cases without a saved seed frame."""
    with (root / "attempts.csv").open(encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            name = row["target"]
            if row["route"] != "preset" or (targets and name not in targets):
                continue
            folder = root / row["directory"]
            path = folder / "observation.npz"
            case = dict(source="recorded", scene=row["scene"], layout=row["layout"], target=name,
                        repeat=int(row["repeat"]), directory=row["directory"], case_id=row["case_id"],
                        scene_sha256=row.get("scene_sha256"), camera_model=row.get("camera_model"))
            if not path.exists():
                yield dict(case, skipped="no_observation", outcome=row["outcome"])
                continue
            with np.load(path) as data, np.load(folder / "reference.npz") as truth:
                actual = reference_pose(truth[name], int(data["stamp_ns"]))
            if actual is None:
                raise ValueError(f"Missing time-aligned reference for {folder}.")
            yield dict(case, path=str(path), actual=actual.tolist())


def fixture_cases(suite_name, targets, folder):
    """Render controlled pairs with visible instance masks, separately from SAM 3 replays."""
    suite = load_suite(suite_name)
    sensor = yaml.safe_load((CONFIG / "gemini305.yaml").read_text(encoding="utf-8"))
    support = load_config(CONFIG / "tabletop.yaml")["support_z_m"]
    for scene, (spec, layouts) in datasets(suite).items():
        for layout, placements in layouts.items():
            names = [n for n, item in spec["layouts"][layout].items()
                     if "query" in item and (not targets or n in targets)]
            if not names:
                continue
            with viewer(scene_path(spec, layout)) as review:
                for repeat, poses in enumerate(placements):
                    review.settle(poses)
                    obs = review.observation()
                    if suite["camera_model"] == "gemini305":
                        depth = Gemini305(sensor["gemini305"]).depth_mm(obs.depth_m, obs.intrinsics)
                        obs = replace(obs, depth_m=depth.astype(np.float32) / 1000)
                    masks = review.masks()
                    for name in names:
                        case = dict(source=suite_name, scene=scene, layout=layout, target=name, repeat=repeat)
                        body = review.data.body(name)
                        actual = np.eye(4)
                        actual[:3, :3] = body.xmat.reshape(3, 3)
                        actual[:3, 3] = body.xpos
                        try:
                            target = tabletop_target(obs, TargetSelected(image_mask=masks[name]), support)
                        except ValueError:
                            yield dict(case, skipped="no_depth_above_support")
                            continue
                        path = folder / f"{scene}_{layout}_{name}_{repeat}.npz"
                        np.savez(path, **asdict(obs), target_image_mask=target.image_mask)
                        yield dict(case, path=str(path), actual=actual.tolist())


def prepare_jobs(cases, folder, settings, include_stl):
    """Prepare matched controls without exposing reference poses to the GPU process."""
    jobs = {}
    protocols = {scene: load_protocol(scene) for scene in {case["scene"] for case in cases}}
    for index, case in enumerate(cases):
        if "skipped" in case:
            continue
        collection = protocols[case["scene"]]["collection"]
        name = case["target"]
        key = mesh_key(collection, name)
        if key not in jobs:
            path = Path("sim/objects") / collection / name
            if prepare_uv(path, folder / f"{key}.npz"):
                variants = ["stl", "flat", "texture"] if include_stl else ["flat", "texture"]
                jobs[key] = dict(mesh=key, settings=settings, stl=str(path / "meshes/cad.stl"),
                                 variants=variants, inputs={})
            else:
                jobs[key] = None
        job = jobs[key]
        if job is None:
            case["skipped"] = "no_explicit_uv"
            continue
        case["mesh"] = key
        job["inputs"][str(index)] = case["path"]
    ready = [job for job in jobs.values() if job]
    if not ready:
        raise ValueError("No eligible RGB-D frames with explicit UV coordinates.")
    write_json(folder / "jobs.json", ready)


def run_worker(folder, output, module="cad_worker"):
    """Use the installed FoundationPose environment without loading ROS Python packages."""
    shared = Path(os.environ.get("SHARED_ROOT", Path.cwd().parent))
    root = Path(os.environ.get("TRACKING_RUNTIME_DIR", shared / ".cache/quadrupedsim/tracking"))
    env = os.environ.copy()
    env.update(SHARED_ROOT=str(shared), OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="2", MPLBACKEND="Agg")
    env["PYTHONPATH"] = os.pathsep.join(map(str, [Path("src/visual_grasping").resolve(),
                                                 root / "FoundationPose", root / "segment-anything-2-real-time"]))
    if env.get("TRACKING_DRIVER_LIBS"):
        env["LD_LIBRARY_PATH"] = env["TRACKING_DRIVER_LIBS"] + ":" + env.get("LD_LIBRARY_PATH", "")
    subprocess.run([root / "foundationpose/bin/python", "-m", f"visual_grasping.evaluation.{module}",
                    folder, output / "poses.jsonl"], check=True, env=env)


@lru_cache(maxsize=None)
def layout_assets(scene, layout):
    """Load the current tool and symmetry metadata once per benchmark layout."""
    spec = load_protocol(scene)
    return tool_dimensions(ET.parse(scene_path(spec, layout)).getroot()), spec["layouts"][layout]


def score(case, record, settings):
    """Compare the raw pose to truth and apply the normal unmodified preset filters."""
    row = {k: v for k, v in case.items() if k not in ("actual", "path")}
    row.update(variant=record["variant"], failure=record.get("failure", ""))
    if "failure" in record:
        return row
    tool, items = layout_assets(case["scene"], case["layout"])
    config = load_config(CONFIG / "tabletop.yaml")
    symmetry = items[case["target"]].get("symmetry")
    with np.load(case["path"]) as data:
        obs = Observation(data["rgb"], data["depth_m"], data["intrinsics"], int(data["stamp_ns"]),
                          str(data["frame"]), str(data["planning_frame"]), data["planning_from_camera"])
        key = "registration_image_mask" if "registration_image_mask" in data else "target_image_mask"
        mask = data[key]
    estimate = np.asarray(record["pose"])
    actual = np.asarray(case["actual"])
    row["mm"], row["deg"] = pose_error(estimate, actual, symmetry)
    row["raw_deg"] = pose_error(estimate, actual)[1]
    row["axis_deg"] = pose_error(estimate, actual, "axial")[1]
    row["iou"] = record["iou"]
    if record["update"] is not None:
        later = np.asarray(record["update"])
        row["drift_mm"], row["drift_deg"] = pose_error(later, estimate, symmetry)
        row["update_iou"] = record["update_iou"]
    key = case["mesh"]
    path = library_directory(config["preset"]["directory"], tool) / f"{key}.yaml"
    pose = TargetPose(obs.stamp_ns, obs.planning_frame, "mesh", estimate)
    config.update(preset_seed=equivalent_pose(pose, symmetry), preset_object=key, preset_path=path,
                  preset_symmetry=symmetry, preset_position_tolerance_m=settings["approach"]["position_tolerance_m"])
    grasps = Preset(config, tool).generate(None, obs)
    heights = [1000 * (lowest_finger_z(g.pose, tool["max_gap_m"], tool) - config["support_z_m"])
               for g in grasps]
    row.update(min_height_mm=min(heights), max_height_mm=max(heights))
    metrics = geometry_probe("preset", config, tool, obs, mask)
    row.update({k: v for k, v in metrics.items() if k != "generation_seconds"})
    return row


def summarize(rows):
    """Report accepted registrations separately from all eligible inputs."""
    valid = [r for r in rows if not r["failure"]]
    summary = dict(inputs=len(rows), registered=len(valid), feasible=sum(r["feasible"] > 0 for r in valid),
                   within_5mm_5deg=sum(r["mm"] <= 5 and r["deg"] <= 5 for r in valid),
                   updates=sum("drift_mm" in r for r in valid),
                   inverted_z=sum(r["axis_deg"] > 90 for r in valid),
                   over_90deg=sum(r["deg"] > 90 for r in valid))
    for key in ("mm", "deg", "drift_mm", "drift_deg"):
        values = [r[key] for r in valid if key in r]
        if values:
            summary["median_" + key] = float(np.median(values))
    return summary


def report(output, cases, settings, include_stl):
    """Check pair coverage before publishing geometry and registration scores."""
    variants = ("stl", "flat", "texture") if include_stl else ("flat", "texture")
    expected = {(str(i), v) for i, case in enumerate(cases) if "skipped" not in case for v in variants}
    with (output / "poses.jsonl").open(encoding="utf-8") as stream:
        records = list(map(json.loads, stream))
    if len(records) != len(expected) or {(r["case"], r["variant"]) for r in records} != expected:
        raise RuntimeError("Incomplete or duplicate CAD comparisons.")
    rows = [score(cases[int(r["case"])], r, settings) for r in records]
    write_rows(output / "metrics.csv", rows)
    summary = {variant: summarize(items) for variant, items in group(rows, "variant").items()}
    write_json(output / "summary.json", summary)
    print(json.dumps(summary, indent=2))


def main():
    """Run a non-destructive registration benchmark in a new result directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument("--recordings", type=Path, help="Completed paired suite with attempts.csv.")
    inputs.add_argument("--suite", help="Frozen suite for an isolated visible-mask test.")
    parser.add_argument("--targets", nargs="+", help="Optional subset of target names.")
    parser.add_argument("--include-stl", action="store_true",
                        help="Also run the production STL baseline on rendered fixtures.")
    parser.add_argument("--output", type=Path, required=True, help="New report directory.")
    args = parser.parse_args()
    settings = yaml.safe_load((CONFIG / "wrist_tracking.yaml").read_text(encoding="utf-8"))
    include_stl = args.include_stl or args.recordings is not None
    backend = {k: v for k, v in settings["foundationpose"].items() if k != "meshes"}
    output = args.output
    with TemporaryDirectory(prefix="cad-pairs-") as tmp:
        folder = Path(tmp)
        cases = list(recorded_cases(args.recordings, args.targets) if args.recordings
                     else fixture_cases(args.suite, args.targets, folder))
        prepare_jobs(cases, folder, backend, include_stl)
        output.mkdir(parents=True)
        write_json(output / "settings.json", backend)
        write_json(output / "cases.json", [{k: v for k, v in case.items() if k != "path"} for case in cases])
        run_worker(folder, output)
        report(output, cases, settings, include_stl)


if __name__ == "__main__":
    main()
