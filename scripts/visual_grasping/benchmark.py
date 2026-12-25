#!/usr/bin/env python3
"""Run a named multi-object benchmark or inspect a single layout interactively."""

import argparse
from collections import deque
from contextlib import ExitStack
import csv
from datetime import datetime
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import rclpy
import yaml

from compare import simulation, summarize
from visual_grasping.configuration import (
    CAD_TRACKERS, CAMERA_MODELS, SCENE_ROOT, STRATEGIES, canonical_strategy, load_interactive, resolve_camera_model, session_settings,
)
from visual_grasping.evaluation.protocol import (
    apply_prompt_profile, bin_boxes, layout_fingerprint, load_protocol, mesh_key, placement_xy, scene_path,
    session_prompt,
)
from visual_grasping.evaluation.pick_place import (
    MODES, SAMPLING, bin_scores, configure, episode_metrics, episode_summary, random_single_targets, reset_poses,
)
from visual_grasping.evaluation.scoring import aggregate
from visual_grasping.evaluation.fixtures import case_id, read_cases
from visual_grasping.evaluation.metrics import diagnostics, wilson
from visual_grasping.evaluation.motion import BASE_CONDITIONS, BASE_SETTINGS, validate_settings
from visual_grasping.interactive.inference import endpoints, healthy
from visual_grasping.perception.grasp_generation.preset import validate_library
from visual_grasping.tool_geometry import library_directory, tool_dimensions


CONFIG = Path("src/visual_grasping/config")


def dump(path, data):
    """Publish a complete JSON record after a trial or progress update."""
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(path)


def cad_spec(collection, name, variant):
    """Use a texture only for registration and report objects without explicit UVs."""
    base = Path("sim/objects") / collection / name
    mesh = {"path": str(base / "meshes/cad.stl")}
    if variant == "texture":
        metadata = json.loads((base / "metadata.json").read_text(encoding="utf-8"))
        uv = base / "meshes/cad_uv.npz"
        if "cad_uv" not in metadata or (metadata["cad_uv"] and not uv.is_file()):
            raise ValueError(f"Missing texture assets for {name}. Run python scripts/objects/prepare.py.")
        if metadata["cad_uv"]:
            mesh["uv_path"] = str(uv)
        else:
            print(f"{name} has no explicit UV coordinates. Using STL.", flush=True)
    return mesh


def session(spec, layout, names, args, folder):
    """Bind an existing grasp route to a layout with separate, user-provided prompts."""
    path = scene_path(spec, layout)
    root = ET.parse(path).getroot() if path.is_file() else None
    if root is None or root.get("model") != layout_fingerprint(spec, layout):
        raise ValueError(f"Missing or stale {path}. Run python -m scripts.visual_grasping.build_benchmark.")
    base = session_settings(CONFIG / "interactive.yaml")
    route = base["routes"][args.route]
    if getattr(args, "preset_tracker", None):
        route["target_tracker"] = args.preset_tracker
    pipeline = yaml.safe_load((CONFIG / base["pipeline_config"]).read_text(encoding="utf-8"))
    tracking = yaml.safe_load((CONFIG / pipeline["tracking_config"]).read_text(encoding="utf-8"))
    if args.sam2_log_only:
        recovery = tracking["foundationpose"]["recovery"]
        if not recovery["enabled"]:
            raise ValueError("Enable SAM 2.1 verification before using --sam2-log-only.")
        recovery["log_only"] = True
    # Registration uses offline CAD only. Model-free tracking receives no mesh.
    tracking["foundationpose"]["meshes"] = {}
    targets = []
    for name in names:
        item = spec["layouts"][layout][name]
        placement_xy(root, item.get("zone"))
        target = {"name": name, "zone": item.get("zone"), **session_prompt(item["query"])}
        if route["target_tracker"] in CAD_TRACKERS:
            key = mesh_key(spec["collection"], name)
            target["mesh"] = key
            if "symmetry" in item:
                pipeline["preset"].setdefault("symmetry", {})[key] = item["symmetry"]
            if args.axial_symmetry and name == args.target:
                # Keep the frozen scene, case ID and scoring convention unchanged.
                pipeline["preset"].setdefault("symmetry", {})[key] = "axial"
            tracking["foundationpose"]["meshes"][key] = cad_spec(spec["collection"], name, args.cad)
        targets.append(target)
    pipeline["tracking_config"] = "tracking.yaml"
    if args.fixed_target:
        pipeline["ik_interp_mpc"]["fixed_target"] = True
    if args.progress_lag_rad is not None:
        pipeline["ik_interp_mpc"]["progress_lag_rad"] = args.progress_lag_rad
    if args.approach_scale is not None:
        pipeline["staged_closed_loop"]["approach_scale"] = args.approach_scale
    pipeline["pick_place"]["lift_m"] = spec["lift_m"]
    # Translate the obstacle crop with the table to retain distant distractors.
    setback = spec.get("base_setback_m", 0.0)
    workspace = [[0.21 + setback, -0.18, 0.004], [0.64 + setback, 0.21, 0.18]]
    if "arena" in spec:
        # Keep every possible distractor inside the source bin in the depth crop.
        _, center, half = next(box for box in bin_boxes(root) if box[0] == "bin1_floor")
        workspace[0][:2] = (center - half)[:2].tolist()
        workspace[1][:2] = (center + half)[:2].tolist()
    pipeline["scene_obstacles"]["workspace_m"] = workspace
    options = {
        "scene": str(path.relative_to(SCENE_ROOT).with_suffix("")),
        "pipeline_config": "pipeline.yaml", "targets": targets, "target_selector": "sam3",
        "camera_model": resolve_camera_model(root, args.camera_model),
        "control_strategy": args.strategy, "visualization": base["visualization"],
        "experiment": {**base["experiment"], "output_dir": str(folder / "interactive")},
        **route,
    }
    folder.mkdir(parents=True)
    for filename, content in (("tracking", tracking), ("pipeline", pipeline), ("session", options)):
        (folder / f"{filename}.yaml").write_text(yaml.safe_dump(content, sort_keys=False), encoding="utf-8")
    config = (folder / "session.yaml").resolve()
    settings = load_interactive(config)
    settings["cad"] = {k: "texture" if "uv_path" in v else "stl"
                       for k, v in tracking["foundationpose"]["meshes"].items()}
    settings["scene_sha256"] = sha256(path.read_bytes()).hexdigest()
    return config, settings, tool_dimensions(root)


def selected_layouts(spec, args):
    """Limit runs by layout and target while keeping every distractor in the scene."""
    groups = {}
    if args.layout and set(args.layout) - set(spec["layouts"]):
        raise ValueError("Unknown layout. Use --list to inspect the benchmark.")
    for layout, objects in spec["layouts"].items():
        if args.layout and layout not in args.layout:
            continue
        targets = [key for key, item in objects.items()
                   if "query" in item and (not args.target or key == args.target)]
        if targets:
            groups[layout] = targets
    if not groups:
        raise ValueError("No matching layout or target. Use --list to inspect the benchmark.")
    return groups


def check_dependencies(pipeline, task):
    """Separate missing reports and model outages from negative predictions."""
    if not task:
        raise RuntimeError("Task process exited without a result. See task.log.")
    if task.get("stage") in {"perception", "generation"} and not task.get("success"):
        for service, port in endpoints(pipeline).items():
            if not healthy(service, port, 3000):
                raise RuntimeError(f"Lost inference service {service} on port {port}.")


def run_episode(evaluation, spec, layout, targets, settings, args, directory, repeat):
    """Reset once, then issue independent visual queries without feeding scores back."""
    sorting = args.mode == "sort"
    names = [target["name"] for target in targets]
    single = names[0] if args.mode in ("single", "random_single") else None
    poses = (spec["fixtures"][layout][repeat] if "fixtures" in spec
             else reset_poses(spec, layout, repeat, evaluation.scene, single))
    active = [single] if single else list(poses)
    pipeline = settings["pipeline"]
    context = {"layout": layout, "repeat": repeat, "mode": args.mode, "sampling": args.sampling,
               "seed": spec["evaluation"]["seed"], "camera_model": settings["camera_model"],
               "scene_sha256": settings["scene_sha256"], "route": args.route, "strategy": args.strategy}
    condition = getattr(args, "condition", None)
    if condition:
        context.update(condition=condition, **args.base_disturbance)
    queue = deque(targets)
    steps, boxes = [], []
    final = {}
    while queue:
        step = len(steps) + 1
        target = queue.popleft()
        name = target["name"]
        path = directory / f"step_{step:02d}_{name}" if sorting else directory
        case = {"expected": name, "poses": poses, "active_objects": active, "zone": target.get("zone"),
                "query": {k: target[k] for k in ("text", "fallback_text", "pixel_uv", "box_xyxy") if k in target}}
        info = {**context, "step": step, "target": name}
        if target.get("mesh"):
            info["cad"] = settings["cad"][target["mesh"]]
            info["preset_symmetry"] = pipeline["preset"].get("symmetry", {}).get(target["mesh"])
        if args.strategy == "staged_closed_loop":
            info["approach_scale"] = pipeline["staged_closed_loop"].get("approach_scale", pipeline["velocity_scale"])
        if args.strategy == "ik_interp_mpc":
            info["fixed_target"] = pipeline["ik_interp_mpc"].get("fixed_target", False)
        info["case_id"] = case_id(args.benchmark, layout, repeat, args.mode, step,
                                  settings["scene_sha256"], settings["camera_model"], case)
        info["directory"] = str(path.relative_to(directory.parents[1 if sorting else 2]))
        print(f"Running {layout} / episode {repeat + 1} / step {step} / {name}", flush=True)
        try:
            if step == 1:
                evaluation.prepare(poses)
            result = evaluation.attempt(
                settings["scene"], pipeline["grasp_generator"], path, case,
                tracker=pipeline["target_tracker"], mesh=target.get("mesh"), shift=None,
                library=None, config=settings["pipeline_config"], strategy=settings["control_strategy"],
                placed_boxes=boxes, base_motion=None if condition == "static" else condition,
                sway_settings=args.base_disturbance if condition else None,
            )
            task = result["task"]
            check_dependencies(pipeline, task)
            if ("fixed_target" in info and "tracking" in task
                    and task["tracking"].get("fixed_target", False) != info["fixed_target"]):
                raise RuntimeError("The controller used a different target update policy than requested.")
            if "preset" in task:
                info["preset_symmetry"] = task["preset"]["symmetry"]
            row = summarize(args.route, args.benchmark, name, condition or "static", result)
            row.update(info)
            if condition:
                motion = result.get("base_motion") or {}
                row.update(motion_triggered=result["motion_triggered"],
                           motion_through_closure=result["motion_through_closure"],
                           motion_end_reason=motion.get("end_reason"), motion_duration_s=motion.get("duration_s"),
                           motion_xy_error_mm=motion.get("max_xy_error_mm"),
                           motion_yaw_error_deg=motion.get("max_yaw_error_deg"))
            symmetry = spec["layouts"][layout][name].get("symmetry")
            row.update(diagnostics(task, path / "reference.npz", name, symmetry))
            if target.get("mesh"):
                library = library_directory(pipeline["preset"]["directory"], tool_dimensions(evaluation.scene))
                row["library_sha256"] = sha256((library / (target["mesh"] + ".yaml")).read_bytes()).hexdigest()
            if "arena" in spec:
                xyz = {k: evaluation.samples[k][-1][1:] for k in active}
                tcp = evaluation.measured_tcp()
                final = bin_scores(evaluation.scene, xyz, tcp)
                result.update(final_xyz_m=xyz, tcp_xyz_m=tcp, bins=final)
                row.update(in_bin=final[name]["in_bin"], in_bins=sum(v["in_bin"] for v in final.values()))
            dump(path / "evaluation.json", {**info, **case, **result, "placed_boxes": boxes, "metrics": row,
                                            "status": row["status"], "outcome": row["outcome"]})
            print(f"{name}: {row['outcome']}, lift {row['lift_mm']} mm, "
                  f"placement error {row['placement_mm']} mm", flush=True)
            if sorting and task.get("success"):
                # Only the controller's own estimated payload and commanded goal are available here.
                boxes.append(task.get("released_box_m") or [
                    *task["placement_xy_m"], task["target_center_m"][2], *task["target_size_m"]])
            elif sorting and task.get("stage") in {"perception", "registration", "generation", "pick_planning"}:
                queue.append(target)
            elif sorting:
                # Do not start a new action while the arm or gripper may be in an unknown state.
                queue.clear()
        except (RuntimeError, TimeoutError) as error:
            final = {}
            path.mkdir(parents=True, exist_ok=True)
            row = {**info, "status": "unavailable", "success": False,
                   "outcome": "execution_error", "error": str(error)}
            dump(path / "evaluation.json", {**row, **case})
            print(f"Evaluation unavailable: {error}", flush=True)
            queue.clear()
        steps.append(row)
        if step >= args.max_attempts:
            queue.clear()
        episode = None
        if not queue and "arena" in spec:
            episode = {**context, "target": "all" if sorting else name,
                       **episode_metrics(steps, names, final)}
            dump(directory / "episode.json", {**episode, "initial_poses": poses, "steps": steps, "bins": final})
            print(f"Final bins: {episode['in_bins']}/{len(names)}, strict: {episode['strict_success']}", flush=True)
        yield row, episode


def planned_episodes(names, mode, repetitions, draws):
    """Yield the round index and requested names before checking dependencies."""
    for repeat in range(repetitions):
        if mode == "random_single":
            yield repeat, [draws[repeat]]
        elif mode == "sort":
            yield repeat, names
        else:
            for name in names:
                yield repeat, [name]


def run_layout(spec, layout, names, args, folder, draws):
    """Check the route once, then reset between independent episodes."""
    config, settings, tool = session(spec, layout, names, args, folder)
    targets = {item["name"]: item for item in settings["targets"]}
    pipeline = settings["pipeline"]
    libraries = library_directory(pipeline["preset"]["directory"], tool)
    unavailable = {}
    for name in dict.fromkeys(draws if draws is not None else names):
        mesh = targets[name].get("mesh")
        try:
            if mesh:
                path = libraries / f"{mesh}.yaml"
                validate_library(yaml.safe_load(path.read_text(encoding="utf-8")), mesh, tool)
        except (OSError, ValueError, yaml.YAMLError) as error:
            outcome = "missing_library" if isinstance(error, FileNotFoundError) else "invalid_library"
            print(f"Unavailable reviewed grasps for {mesh}: {error}", flush=True)
            unavailable[name] = {"error": str(error), "outcome": outcome}
    if args.interactive:
        if unavailable:
            raise ValueError("Select a target with reviewed grasps using --target.")
        os.execvp("ros2", ["ros2", "launch", "visual_grasping", "interactive.launch.py", f"config:={config}"])

    # Start the simulator only if at least one scheduled episode can run.
    with ExitStack() as stack:
        evaluation = None
        for repeat, requested in planned_episodes(names, args.mode, args.repetitions, draws):
            if getattr(args, "repeat_index", None) is not None and repeat != args.repeat_index:
                continue
            sorting = args.mode == "sort"
            directory = (folder / f"episode_{repeat:03d}" if sorting
                         else folder / requested[0] / f"trial_{repeat:03d}")
            missing = next((key for key in requested if key in unavailable), None)
            if missing is not None:
                # Record the original draw, even when another class has a usable library.
                row = {"layout": layout, "target": missing, "repeat": repeat,
                       "mode": args.mode, "sampling": args.sampling, "seed": args.seed,
                       "route": args.route, "strategy": args.strategy,
                       "status": "unavailable", "success": False, **unavailable[missing]}
                directory.mkdir(parents=True)
                dump(directory / "evaluation.json", row)
                episode = None
                if "arena" in spec:
                    episode = {**row, "target": "all" if sorting else missing,
                               **episode_metrics([], requested, {})}
                    dump(directory / "episode.json", episode)
                yield row, episode
                continue
            if evaluation is None:
                node = rclpy.create_node("visual_grasp_benchmark")
                stack.callback(node.destroy_node)
                evaluation = stack.enter_context(simulation(
                    node, config, None, None, settings, folder / "simulation", motion_tests=bool(args.condition)))
            batch = [targets[key] for key in requested]
            yield from run_episode(evaluation, spec, layout, batch, settings, args, directory, repeat)


def write_csv(path, rows):
    """Save partial results too, allowing a long series to be inspected during execution."""
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def report(folder, rows, episodes):
    """Keep partial step results separate from completed episode scores."""
    write_csv(folder / "summary.csv", rows)
    summary = aggregate(rows)
    summary["wilson_95"] = wilson(summary["successes"], summary["attempted"])
    if episodes:
        write_csv(folder / "episodes.csv", episodes)
        summary["episodes"] = episode_summary(episodes)
    dump(folder / "summary.json", summary)


def main():
    """Run the selected route over the chosen layouts with independent resets."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("benchmark", help="Name under config/benchmarks, without .yaml.")
    parser.add_argument("--preset-tracker", choices=CAD_TRACKERS, help="Override the preset route CAD tracker.")
    parser.add_argument("--repeat-index", type=int, help="Run one zero-based frozen fixture repeat.")
    parser.add_argument("--route", choices=("point2pose", "preset"), default="point2pose")
    parser.add_argument("--condition", choices=BASE_CONDITIONS,
                        help="Use the evaluation fixture with a static base or continuous sway.")
    parser.add_argument("--base-disturbance", type=json.loads, help=argparse.SUPPRESS)
    parser.add_argument("--sam2-log-only", action="store_true",
                        help="Log SAM 2.1 checks without withholding or re-registering tracked poses.")
    parser.add_argument("--fixed-target", action="store_true",
                        help="Static IK-MPC ablation: track the preset but hold the first registration for control.")
    parser.add_argument("--progress-lag-rad", type=float,
                        help="Override the IK-MPC reference progress lag threshold in radians.")
    parser.add_argument("--cad", choices=("stl", "texture"), default="stl",
                        help="Preset registration mesh. Use STL for objects without UVs.")
    parser.add_argument("--camera-model", choices=CAMERA_MODELS, default="auto")
    parser.add_argument("--strategy", type=canonical_strategy, choices=STRATEGIES, default="staged_closed_loop")
    parser.add_argument("--layout", action="append", help="Use a named layout. Repeat for multiple layouts.")
    parser.add_argument("--target", help="Limit the requested object in single or targeted mode.")
    parser.add_argument("--axial-symmetry", action="store_true",
                        help="Treat rotations about the selected preset target's CAD Z axis as equivalent.")
    parser.add_argument("--approach-scale", type=float,
                        help="Override MoveIt velocity and acceleration scaling only for monitored pregrasp travel.")
    parser.add_argument("--mode", choices=MODES, default="targeted",
                        help="Select one of four, isolate a specified or random class, or sort all four.")
    parser.add_argument("--sampling", choices=SAMPLING,
                        help="Placement only. Default: jitter for targeted, random otherwise.")
    parser.add_argument("--seed", type=int, help="Nonnegative seed shared across routes.")
    parser.add_argument("--fixtures", help="Frozen targeted benchmark poses, with matching seed and repetitions.")
    prompts = parser.add_mutually_exclusive_group()
    prompts.add_argument("--prompt-profile", help="Text overrides under config/benchmarks/prompts, without .yaml.")
    prompts.add_argument("--prompt-fallback", help="Use the named profile only on an original prompt miss.")
    parser.add_argument("--max-attempts", type=int, help="Sort budget including retries. Default: four.")
    parser.add_argument("--repetitions", type=int,
                        help="Total rounds for random_single and sort, otherwise rounds per selected target.")
    parser.add_argument("--output", type=Path, help="A new results directory.")
    parser.add_argument("--interactive", action="store_true", help="Open one layout in MuJoCo and RViz.")
    parser.add_argument("--list", action="store_true", help="Show the selected layouts without starting ROS.")
    args = parser.parse_args()
    if args.preset_tracker and args.route != "preset":
        parser.error("--preset-tracker requires --route preset.")
    if args.sam2_log_only and (args.route != "preset" or args.preset_tracker == "point2pose_model"):
        parser.error("--sam2-log-only requires preset tracking with FoundationPose or M3T.")
    if args.fixed_target and (args.route != "preset" or args.strategy != "ik_interp_mpc"
                              or args.condition != "static" or args.interactive):
        parser.error("--fixed-target requires a static preset benchmark with ik_interp_mpc.")
    if args.progress_lag_rad is not None and (
            args.strategy != "ik_interp_mpc" or not math.isfinite(args.progress_lag_rad)
            or args.progress_lag_rad <= 0):
        parser.error("--progress-lag-rad requires ik_interp_mpc and a finite positive threshold.")
    if args.cad == "texture" and args.route != "preset":
        parser.error("--cad texture requires --route preset.")
    if args.axial_symmetry and (args.route != "preset" or not args.target or args.mode not in ("targeted", "single")):
        parser.error("--axial-symmetry requires --route preset with one --target in targeted or single mode.")
    if args.approach_scale is not None and (args.strategy != "staged_closed_loop" or not 0 < args.approach_scale <= 1):
        parser.error("--approach-scale requires staged_closed_loop and a value in (0, 1].")
    try:
        if args.condition:
            if args.interactive or args.mode != "targeted":
                parser.error("Instrumented base conditions require a non-interactive targeted benchmark.")
            if args.base_disturbance is None:
                args.base_disturbance = BASE_SETTINGS.copy()
            validate_settings(args.base_disturbance)
        elif args.base_disturbance is not None:
            parser.error("Base settings require --condition.")
        spec = load_protocol(args.benchmark)
        if args.interactive and (args.mode != "targeted" or args.sampling not in (None, "fixed")
                                 or args.seed is not None):
            parser.error("Interactive sessions use the fixed layout. Use batch mode for sampled episodes.")
        if args.max_attempts is not None and (args.mode != "sort" or args.max_attempts < 4):
            parser.error("--max-attempts requires --mode sort and a value of at least four.")
        if args.max_attempts is None:
            args.max_attempts = 4 if args.mode == "sort" else 1
        configure(spec, args.mode, "fixed" if args.interactive else args.sampling, args.seed, args.target)
        args.sampling = spec["evaluation"]["sampling"]
        args.seed = spec["evaluation"]["seed"]
        groups = selected_layouts(spec, args)
    except (OSError, KeyError, ValueError) as error:
        parser.error(str(error))
    if args.interactive and len(groups) != 1:
        parser.error("Choose one layout for --interactive.")
    if args.interactive and args.repetitions is not None:
        parser.error("Use --repetitions only for batch evaluation.")
    if args.repetitions is None:
        args.repetitions = spec["evaluation"]["repetitions"]
    if args.repeat_index is not None and (not args.fixtures or args.mode != "targeted" or args.interactive
                                          or not 0 <= args.repeat_index < args.repetitions):
        parser.error("--repeat-index requires a valid repeat in a targeted batch with --fixtures.")
    if args.repetitions < 1:
        parser.error("Expected a positive --repetitions value.")
    try:
        if args.fixtures:
            spec["fixtures"] = read_cases(args.fixtures, spec, args.repetitions)
        if args.prompt_profile or args.prompt_fallback:
            apply_prompt_profile(spec, args.prompt_profile or args.prompt_fallback, fallback=bool(args.prompt_fallback))
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
        parser.error(str(error))
    schedules = {}
    if args.mode == "random_single":
        schedules = {layout: random_single_targets(spec, layout, args.repetitions) for layout in groups}
    if args.list:
        for layout, names in groups.items():
            print(layout, *schedules.get(layout, names))
        return 0
    output = args.output or (Path("results/visual_grasping/benchmarks") / args.benchmark /
                             datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    if output.exists():
        parser.error("Use a new output directory.")
    output.mkdir(parents=True)
    dump(output / "protocol.json", {"protocol": spec, "selection": groups,
         **({"target_schedule": schedules} if schedules else {}),
         "options": {key: value for key, value in vars(args).items() if key != "output"}})
    print(f"Results: {output}", flush=True)
    rows, episodes = [], []
    rclpy.init()
    try:
        for layout, names in groups.items():
            for row, episode in run_layout(spec, layout, names, args, output / layout, schedules.get(layout)):
                rows.append(row)
                if episode is not None:
                    episodes.append(episode)
                report(output, rows, episodes)
    except (RuntimeError, ValueError, TimeoutError) as error:
        print(f"Benchmark aborted: {error}", flush=True)
        return 2
    finally:
        rclpy.try_shutdown()
    summary = aggregate(rows)
    print(f"Physical successes: {summary['successes']}/{summary['attempted']}, "
          f"unavailable: {summary['unavailable']}")
    if episodes:
        totals = episode_summary(episodes)
        print(f"Successful episodes: {totals['bin_successes']}/{totals['scored']} by bins, "
              f"{totals['strict_successes']}/{totals['scored']} strict.")
        return 0 if not summary["unavailable"] and all(e["strict_success"] for e in episodes) else 1
    return 0 if rows and all(r["success"] for r in rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
