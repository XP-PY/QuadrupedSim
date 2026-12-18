#!/usr/bin/env python3
"""Replay FoundationPose registration and tracking sweeps on recorded preset trials."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import yaml

from scripts.visual_grasping.compare_cad import recorded_cases, run_worker
from visual_grasping.evaluation.metrics import pose_error, reference_pose
from visual_grasping.evaluation.modules import CONFIG
from visual_grasping.evaluation.protocol import load_protocol, mesh_key, scene_path
from visual_grasping.evaluation.replay import viewer
from visual_grasping.evaluation.reporting import group, write_json, write_rows
from visual_grasping.perception.target_tracking import TargetPose
from visual_grasping.perception.target_tracking.symmetry import equivalent_pose
from visual_grasping.sensors.gemini305 import Gemini305


def inputs(case):
    """Read the applied tracking settings and recorded observations for one trial."""
    directory = Path(case["path"]).parent
    settings = yaml.safe_load((directory.parents[1] / "tracking.yaml").read_text(encoding="utf-8"))
    task = json.loads((directory / "result.json").read_text(encoding="utf-8"))
    return settings, task


def exposures(samples, gap_ms):
    """Optionally subdivide gaps after the first update while retaining all original stamps."""
    previous = None
    for sample in samples:
        stamp = sample["stamp_ns"]
        if previous is not None and gap_ms:
            duration = stamp - previous
            count = int(np.ceil(duration / (gap_ms * 1_000_000)))
            if count > 1 and duration * 30 < count * 1_000_000_000:
                raise ValueError("Subdividing this gap would exceed 30 Hz. Increase --max-gap-ms.")
            for step in range(1, count):
                yield dict(stamp_ns=previous + duration * step // count, phase="extra")
        yield sample
        previous = stamp


def render(case, samples, sensor, path, destination):
    """Reconstruct wrist images once per trial using the measured joints at each capture."""
    rgb, depth, tf, stamps = [], [], [], []
    if samples:
        with np.load(case["path"]) as data:
            k, start, transform = data["intrinsics"], int(data["stamp_ns"]), data["planning_from_camera"]
        with np.load(Path(case["path"]).with_name("reference.npz")) as truth:
            state = dict(truth)
        camera = Gemini305(sensor)
        # Extra exposures must not change the noise drawn at the recorded timestamps.
        extra = Gemini305(dict(sensor, seed=sensor["seed"] + 10000))
        with viewer(path) as review:
            review.restore(state, start / 1e9)
            mm, deg = pose_error(review.observation().planning_from_camera, transform)
            if mm > 2 or deg > 0.5:
                raise ValueError("Reconstructed wrist pose disagrees with the seed camera.")
            for sample in samples:
                stamp = sample["stamp_ns"]
                review.restore(state, stamp / 1e9)
                obs = review.observation()
                rgb.append(obs.rgb)
                source = extra if sample["phase"] == "extra" else camera
                depth.append(source.depth_mm(obs.depth_m, k).astype(np.float32) / 1000)
                tf.append(obs.planning_from_camera)
                stamps.append(stamp)
    np.savez(destination, rgb=rgb, depth=depth, tf=tf, stamp=stamps)


def prepare(cases, folder, config):
    """Check provenance and isolate the GPU worker from the simulation reference."""
    jobs = []
    for index, case in enumerate(cases):
        if "skipped" in case:
            continue
        settings, task = inputs(case)
        spec = load_protocol(case["scene"])
        path = scene_path(spec, case["layout"])
        if case["camera_model"] != "gemini305" or sha256(path.read_bytes()).hexdigest() != case["scene_sha256"]:
            raise ValueError("Expected the original scene XML and the Gemini 305 camera.")
        key = mesh_key(spec["collection"], case["target"])
        backend = settings["foundationpose"]
        mesh = backend.pop("meshes")[key]
        if backend != config.setdefault("backend", backend) or not backend["recovery"]["enabled"]:
            raise ValueError("All recordings must use the same verified FoundationPose configuration.")
        if backend["register_iterations"] not in config["register"]:
            raise ValueError("The registration sweep must include the recorded registration count.")
        name = str(index)
        samples = task.get("tracking", {}).get("samples", [])
        sequence = list(exposures(samples, config["max_gap_ms"]))
        render(case, sequence, config["sensor"], path, folder / (name + ".npz"))
        jobs.append(dict(case=name, target=case["target"], mesh=mesh, settings=backend, path=case["path"],
                         register=config["register"], track=config["track"]))
    if not jobs:
        raise ValueError("No eligible observations.")
    write_json(folder / "jobs.json", jobs)
    print(f"Prepared {len(jobs)} recorded inputs.", flush=True)


def pose(matrix, stamp, symmetry, anchor=None):
    """Apply the same mesh symmetry convention as the preset controller."""
    return equivalent_pose(TargetPose(stamp, "base", "mesh", np.asarray(matrix)), symmetry, anchor)


def score_sequence(case, task, limits, start, frames, steps, info, gap_ms):
    """Measure the error induced at the same locked TCP on each recorded exposure."""
    tracking = task["tracking"]
    symmetry = task["preset"].get("symmetry")
    initial = pose(start, task["capture_ns"], symmetry)
    actual = pose(case["actual"], task["capture_ns"], symmetry)
    tcp = np.asarray(tracking["seed_tcp"])
    with np.load(Path(case["path"]).with_name("reference.npz")) as data:
        trace = data[case["target"]]
    rows = []
    samples = exposures(tracking["samples"], None if steps == "recorded" else gap_ms)
    for sample, frame in zip(samples, frames, strict=True):
        stamp = frame["stamp_ns"]
        reference = reference_pose(trace, stamp)
        if stamp != sample["stamp_ns"] or reference is None:
            raise ValueError("Missing or misaligned reference for tracking.")
        truth = pose(reference, stamp, symmetry, actual).motion_from(actual) @ tcp
        row = dict(info, steps=steps, phase=sample["phase"], stamp_ns=stamp, state=frame["state"],
                   mask_iou=frame.get("mask_iou"), retried=frame["registration_attempted"])
        if steps == "recorded":
            row["ms"] = sample["inference_s"] * 1000
            change = None if sample["stale"] else sample.get("motion_from_seed")
        else:
            row["ms"] = frame["ms"]
            change = None if frame["pose"] is None else pose(frame["pose"], stamp, symmetry, initial).motion_from(initial)
        if change is not None:
            proposed = np.asarray(change) @ tcp
            row["change_mm"], row["change_deg"] = pose_error(proposed, tcp)
            row["error_mm"], row["error_deg"] = pose_error(proposed, truth)
            # This diagnostic isolates tilt without declaring any new object symmetries.
            moved = np.asarray(change) @ np.asarray(case["actual"])
            row["axis_error_deg"] = pose_error(moved, reference, "axial")[1]
            row["over_limit"] = (row["change_mm"] > 1000 * limits["max_translation_m"]
                                 or row["change_deg"] > limits["max_rotation_deg"])
            row["in_tolerance"] = (row["error_mm"] <= 1000 * limits["position_tolerance_m"]
                                   and row["error_deg"] <= limits["rotation_tolerance_deg"])
        rows.append(row)
    return rows


def summarize_frames(rows):
    """Count withheld poses separately from excessive motion requests and measured errors."""
    valid = [r for r in rows if "error_mm" in r]
    result = dict(frames=len(rows), withheld=len(rows) - len(valid), retries=sum(r["retried"] for r in rows),
                  over_limit=sum(r["over_limit"] for r in valid), in_tolerance=sum(r["in_tolerance"] for r in valid))
    if valid:
        for key in ("error_mm", "error_deg", "axis_error_deg", "change_mm", "change_deg"):
            result["max_" + key] = max(r[key] for r in valid)
            result["median_" + key] = float(np.median([r[key] for r in valid]))
    return result


def timing(rows):
    """Report time percentiles with host-device synchronization for replayed frames."""
    median, p95 = np.percentile([r["ms"] for r in rows], [50, 95])
    return dict(median_ms=float(median), p95_ms=float(p95))


def report(cases, output, config):
    """Check paired coverage and publish separate registration, frame and path metrics."""
    with (output / "poses.jsonl").open(encoding="utf-8") as stream:
        records = list(map(json.loads, stream))
    expected = {str(i) for i, case in enumerate(cases) if "skipped" not in case}
    if len(records) != len(expected) or {r["case"] for r in records} != expected:
        raise ValueError("Incomplete or duplicate replay records.")
    registrations, frames, sequences = [], [], []
    base = str(config["backend"]["register_iterations"])
    for record in records:
        case = cases[int(record["case"])]
        info = {k: case[k] for k in ("case_id", "target", "repeat", "scene", "layout")}
        settings, task = inputs(case)
        preset = task["preset"]
        observed = np.asarray(preset["raw_planning_from_object"])
        trials = record["registrations"]
        if set(trials) != set(map(str, config["register"])):
            raise ValueError("Incomplete registration sweep.")
        for steps, result in trials.items():
            row = dict(info, steps=steps, ms=result["ms"], failure=result.get("failure", ""))
            if "pose" in result:
                matrix = np.asarray(result["pose"])
                row["mm"], row["deg"] = pose_error(matrix, np.asarray(case["actual"]), preset.get("symmetry"))
                row["original_mm"], row["original_deg"] = pose_error(matrix, observed, preset.get("symmetry"))
            registrations.append(row)
        samples = task.get("tracking", {}).get("samples", [])
        if not samples:
            continue
        branches = record["updates"]
        if "failure" not in trials[base] and set(branches) != set(map(str, config["track"])):
            raise ValueError("Incomplete tracking sweep.")
        for steps, updates in dict(recorded=samples, **branches).items():
            start = observed if steps == "recorded" else trials[base]["pose"]
            rows = score_sequence(case, task, settings["approach"], start, updates, steps, info,
                                  config.get("max_gap_ms"))
            frames.extend(rows)
            sequences.append(dict(info, steps=steps, **summarize_frames(rows)))
    write_rows(output / "registrations.csv", registrations)
    write_rows(output / "frames.csv", frames)
    write_rows(output / "sequences.csv", sequences)
    summary = dict(cases=len(cases), skipped=len(cases) - len(records), registration={}, tracking={})
    for steps, rows in group(registrations, "steps").items():
        valid = [r for r in rows if not r["failure"]]
        stats = dict(inputs=len(rows), registered=len(valid), **timing(rows))
        if valid:
            stats.update(within_5mm_5deg=sum(r["mm"] <= 5 and r["deg"] <= 5 for r in valid),
                         median_mm=float(np.median([r["mm"] for r in valid])),
                         median_deg=float(np.median([r["deg"] for r in valid])),
                         over_90deg=sum(r["deg"] > 90 for r in valid))
        summary["registration"][steps] = stats
    paths = group(sequences, "steps")
    summary["uninitialized_paths"] = len(paths["recorded"]) - len(paths[str(config["track"][0])])
    for steps, rows in group(frames, "steps").items():
        stats = summarize_frames(rows)
        stats.update(paths=len(paths[steps]),
                     interrupted=sum(r["withheld"] > 0 for r in paths[steps]),
                     over_limit_paths=sum(r["over_limit"] > 0 for r in paths[steps]),
                     all_in_tolerance=sum(r["in_tolerance"] == r["frames"] for r in paths[steps]),
                     **timing(rows))
        summary["tracking"][steps] = stats
    if config.get("max_gap_ms"):
        common = [r for r in frames if r["phase"] != "extra" and r["steps"] != "recorded"]
        write_rows(output / "matched_sequences.csv", [
            dict(case_id=uid, target=path[0]["target"], steps=steps, **summarize_frames(path))
            for steps, branch in group(common, "steps").items()
            for uid, path in group(branch, "case_id").items()
        ])
    write_json(output / "summary.json", summary)
    print(json.dumps(summary, indent=2))


def main():
    """Create a fresh experiment or rescore the saved estimates without invoking the GPU."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recordings", type=Path, required=True, help="Recorded preset suite directory.")
    parser.add_argument("--output", type=Path, required=True, help="Experiment directory.")
    parser.add_argument("--targets", nargs="+", help="Restrict the sweep to these target names.")
    parser.add_argument("--register", type=int, nargs="+", default=[1, 3, 5, 8])
    parser.add_argument("--track", type=int, nargs="+", default=[1, 2, 3, 5])
    parser.add_argument("--depth-seed", type=int, help="Override the noise seed only for reconstructed frames.")
    parser.add_argument("--max-gap-ms", type=int, help="Subdivide long gaps between updates for a cadence test.")
    parser.add_argument("--rescore", action="store_true", help="Rebuild tables from existing poses and settings.")
    args = parser.parse_args()
    output = args.output
    if args.rescore:
        config = json.loads((output / "settings.json").read_text(encoding="utf-8"))
    else:
        for counts in (args.register, args.track):
            if min(counts) < 1 or len(set(counts)) != len(counts):
                parser.error("Each sweep requires distinct positive iteration counts.")
        sensor = yaml.safe_load((CONFIG / "gemini305.yaml").read_text(encoding="utf-8"))["gemini305"]
        if args.depth_seed is not None:
            sensor["seed"] = args.depth_seed
        if args.max_gap_ms is not None and args.max_gap_ms < 34:
            parser.error("Use at least 34 ms for the simulated 30 Hz camera.")
        config = dict(targets=args.targets, register=args.register, track=args.track, sensor=sensor,
                      max_gap_ms=args.max_gap_ms)
    cases = list(recorded_cases(args.recordings, config["targets"]))
    ids = [case["case_id"] for case in cases]
    if args.rescore:
        if ids != config["cases"]:
            raise ValueError("The recording IDs differ from the original sweep.")
    else:
        output.mkdir(parents=True)
        config["cases"] = ids
        with TemporaryDirectory(prefix="pose-iterations-") as tmp:
            folder = Path(tmp)
            prepare(cases, folder, config)
            write_json(output / "settings.json", config)
            run_worker(folder, output, "iteration_worker")
    report(cases, output, config)


if __name__ == "__main__":
    main()
