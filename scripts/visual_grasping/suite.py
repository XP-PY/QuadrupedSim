#!/usr/bin/env python3
"""Freeze, execute and audit a versioned pair of end-to-end benchmarks."""

import argparse
from collections import Counter
from datetime import datetime
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from importlib.metadata import version

from visual_grasping.evaluation.fixtures import SUITES, freeze_cases, load_suite
from visual_grasping.evaluation.matrix import collect, datasets, schedule
from visual_grasping.evaluation.protocol import PROMPTS
from visual_grasping.evaluation.reporting import group, module_dashboard, publish, write_json, write_rows


def file_hash(path):
    """Return a stable hash of a saved model input without embedding a host path."""
    checksum = sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            checksum.update(block)
    return checksum.hexdigest()


def checkpoint_hashes():
    """Fingerprint local default model files, without claiming remote service identities."""
    cache = Path(os.environ.get("SHARED_ROOT", Path.cwd().parent)) / ".cache/checkpoints"
    models = Path(os.environ.get("QUADRUPEDSIM_MODEL_DIR", cache / "quadrupedsim"))
    grasp = Path(os.environ.get("GRASPGENX_CHECKPOINT_DIR", models / "graspgenx"))
    files = {
        "sam3": Path(os.environ.get("SAM3_CHECKPOINT_DIR", cache / "sam3")) / "sam3.pt",
        "sam2": Path(os.environ.get("SAM2_CHECKPOINT_DIR", cache / "sam2")) / "sam2.1_hiera_small.pt",
        "graspgenx_gen": grasp / "release/gen/epoch_736.pth",
        "graspgenx_dis": grasp / "release/dis/epoch_1056.pth",
        "point2pose": models / "point2pose/causal_bootstapir_checkpoint.pt",
        "superpoint": models / "point2pose/hub/checkpoints/superpoint_v1.pth",
    }
    for directory in ("2023-10-28-18-33-37", "2024-01-11-20-02-45"):
        files["foundationpose_" + directory] = models / "foundationpose" / directory / "model_best.pth"
    return {name: file_hash(path) if path.is_file() else None for name, path in files.items()}


def record_plan(root, suite, plan, *, include_weights=True):
    """Persist the full denominator and configuration hashes before execution."""
    files = [SUITES / suite["fixtures"]]
    if suite.get("prompt_profile"):
        files.append(PROMPTS / (suite["prompt_profile"] + ".yaml"))
    base = SUITES.parent.parent
    files.extend(base / filename for filename in (
        "tabletop.yaml", "interactive.yaml", "wrist_tracking.yaml", "gemini305.yaml"))
    files.extend(SUITES.parent / f"{name}.yaml" for name in suite["benchmarks"])
    files += sorted((base.parent / "visual_grasping").rglob("*.py"))
    files += sorted(Path("scripts/visual_grasping").glob("*.py"))
    manifest = {"suite": suite, "files": {str(p): file_hash(p) for p in files}, "trials": plan,
                "packages": {k: version(k) for k in ("mujoco", "numpy", "scipy", "Pillow")}}
    if include_weights:
        manifest["local_checkpoints"] = checkpoint_hashes()
    write_json(root / "plan.json", manifest)
    write_rows(root / "plan.csv", plan)


def launch_jobs(output, suite, plan):
    """Run serially on the same hardware and keep nonzero exits separate from scores."""
    env = os.environ.copy()
    env.pop("PYTHONPATH", None)
    # A sourced project venv must not shadow the system interpreter used by ROS 2.
    virtual_bin = str(Path(sys.executable).parent)
    env["PATH"] = os.pathsep.join(p for p in env["PATH"].split(os.pathsep) if p != virtual_bin)
    env.pop("VIRTUAL_ENV", None)
    env.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    codes = {}
    for job, trials in group(plan, "job").items():
        row = trials[0]
        cmd = ["bash", "scripts/visual_grasping/run.sh", "--benchmark", row["scene"], "--mode", "targeted",
               "--sampling", "random", "--fixtures", str(SUITES / suite["fixtures"]), "--seed", str(suite["seed"]),
               "--repetitions", str(suite["benchmarks"][row["scene"]]), "--camera-model", row["camera_model"],
               "--strategy", row["strategy"], "--route", row["route"], "--output", str(output / job)]
        if row["route"] == "preset":
            cmd.extend(["--cad", suite.get("cad", "stl")])
        if suite.get("prompt_profile"):
            option = "--prompt-fallback" if suite.get("prompt_fallback") else "--prompt-profile"
            cmd.extend([option, suite["prompt_profile"]])
        print(f"Running {job} ({len(trials)} trials)", flush=True)
        codes[job] = subprocess.run(cmd, env=env, check=False).returncode
        write_json(output / "exit_codes.json", codes)
        if codes[job] not in (0, 1):
            print(f"Job exited with status {codes[job]}. Partial results will be retained.", flush=True)
    return codes


def modules(output, suite, sets, plan, selection_only):
    """Save independent module measurements separately from all physical scores."""
    from visual_grasping.evaluation.modules import probe_layout

    identifiers = {(r["scene"], r["layout"], r["repeat"], r["target"]): r["case_id"] for r in plan}
    results = []
    for name, (spec, frozen) in sets.items():
        for layout, poses in frozen.items():
            directory = output / name / layout
            for row in probe_layout(spec, layout, poses, suite["camera_model"], suite["routes"],
                                    directory, selection_only=selection_only):
                row["case_id"] = identifiers[name, layout, row["repeat"], row["target"]]
                results.append(row)
                write_rows(output / "modules.csv", results)
                print(f"{name}/{layout}/{row['target']} [{row['repeat']}]: "
                      f"{row.get('selection', 'unavailable')}, IoU={row.get('mask_iou')}", flush=True)
    summary = {}
    for name, rows in group(results, "scene").items():
        available = [r for r in rows if "mask_pass" in r]
        summary[name] = {"requested": len(rows), "selection_available": len(available),
                         "selection_pass": sum(r["mask_pass"] for r in available),
                         "outcomes": dict(Counter(r.get("selection", "unavailable") for r in rows))}
        for generator in ("graspgenx", "preset"):
            values = [r[generator + "_feasible"] for r in rows if generator + "_feasible" in r]
            if values:
                summary[name][generator] = {"available": len(values), "has_feasible_grasp": sum(v > 0 for v in values)}
    write_json(output / "modules.json", summary)
    module_dashboard(output, summary, results)
    return int(any(any(key.endswith("_error") for key in row) for row in results))


def main():
    """Validate CLI options, prepare immutable inputs and select one evaluation phase."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("suite", help="YAML stem under config/benchmarks/suites.")
    prompts = parser.add_mutually_exclusive_group()
    prompts.add_argument("--prompt-profile", help="Text overrides under config/benchmarks/prompts, without .yaml.")
    prompts.add_argument("--prompt-fallback", help="Use the named profile only on an original prompt miss.")
    parser.add_argument("--output", type=Path, help="New directory or an existing suite for --report-only.")
    parser.add_argument("--videos", action="store_true", help="Render measured failure replays with ffmpeg.")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--freeze", action="store_true", help="Create a new versioned fixture JSON without overwriting.")
    mode.add_argument("--plan-only", action="store_true", help="Write the paired trial list without starting ROS.")
    mode.add_argument("--selection-only", action="store_true", help="Measure text segmentation without arm motion.")
    mode.add_argument("--modules-only", action="store_true", help="Also probe geometry with reference masks and poses.")
    mode.add_argument("--report-only", action="store_true", help="Re-score evidence without launching model services.")
    args = parser.parse_args()
    if args.videos and (args.modules_only or args.selection_only or args.plan_only or args.freeze):
        parser.error("Videos require recorded physical attempts.")
    if args.videos and not shutil.which("ffmpeg"):
        parser.error("Install ffmpeg before requesting videos.")
    try:
        suite = load_suite(args.suite)
        if args.prompt_profile or args.prompt_fallback:
            if args.freeze:
                parser.error("Choose prompts when running a suite, after freezing the original inputs.")
            suite["prompt_profile"] = args.prompt_profile or args.prompt_fallback
            suite["prompt_fallback"] = bool(args.prompt_fallback)
        if args.freeze:
            if args.output:
                parser.error("Choose the fixture filename in the suite YAML.")
            path = SUITES / suite["fixtures"]
            data = freeze_cases(suite)
            with path.open("x", encoding="utf-8") as stream:
                json.dump(data, stream, indent=2, allow_nan=False)
                stream.write("\n")
            print(f"Created {path}")
            return 0
        sets = datasets(suite)
        plan = schedule(suite, sets)
        root = args.output or (Path("results/visual_grasping/benchmarks") / args.suite /
                               datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        jobs = group(plan, "job")
        if args.report_only:
            if not args.output or not any((root / job / "protocol.json").is_file() for job in jobs):
                parser.error("Pass an existing physical suite directory with --output.")
            if (root / "plan.json").is_file():
                recorded = json.loads((root / "plan.json").read_text(encoding="utf-8"))
                if (recorded["trials"] != plan or
                        recorded["suite"].get("prompt_profile") != suite.get("prompt_profile") or
                        recorded["suite"].get("prompt_fallback", False) != suite.get("prompt_fallback", False) or
                        recorded["suite"].get("cad", "stl") != suite.get("cad", "stl")):
                    parser.error("Current fixtures or scene differ from the recorded plan.")
        else:
            root.mkdir(parents=True, exist_ok=False)
            record_plan(root, suite, plan, include_weights=not args.plan_only)
        print(f"Results: {root}", flush=True)
        if args.modules_only or args.selection_only:
            print(f"Module queries: {len({r['case_id'] for r in plan})}. No arm motion.", flush=True)
            return modules(root, suite, sets, plan, args.selection_only)
        print(f"Scheduled physical trials: {len(plan)}", flush=True)
        if args.plan_only:
            return 0
        codes = {} if args.report_only else launch_jobs(root, suite, plan)
        rows = collect(root, plan, sets, args.videos)
        report = publish(root, args.suite, rows)
        for job, scores in report["jobs"].items():
            print(f"{job}: {scores['successes']}/{scores['attempted']} strict, "
                  f"{scores['unavailable']} unavailable, {scores['review_errors']} review errors, "
                  f"{scores['video_errors']} video errors.")
        if any(code not in (0, 1) for code in codes.values()):
            return 2
        if any("review_error" in r or "video_error" in r for r in rows):
            return 1
        return 0 if args.report_only else int(any(not r.get("success") for r in rows))
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
