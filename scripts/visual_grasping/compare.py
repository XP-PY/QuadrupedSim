#!/usr/bin/env python3
"""Compare grasp controllers on static, smoothly moving and base-disturbed trials."""

import argparse
from copy import copy
from contextlib import contextmanager
import csv
from datetime import datetime
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import rclpy
from controller_manager_msgs.srv import ListControllers

from evaluate import Evaluation, read_cases
from visual_grasping.configuration import (
    CAMERA_MODELS, MPC_STRATEGIES, SERVO_STRATEGIES, STRATEGIES, canonical_strategy,
    load_interactive, resolve_camera_model, session_settings,
)
from visual_grasping.evaluation.motion import BASE_PROFILES, CONDITIONS, write_report
from visual_grasping.interactive.inference import pending_service
from visual_grasping.planning_execution.ros_calls import service
from visual_grasping.tool_geometry import library_directory, tool_dimensions


@contextmanager
def simulation(node, config, route, scene, settings, directory, *, motion_tests=False):
    """Wait for both motion controllers before yielding a resettable private simulation."""
    # Allow DDS discovery before checking for conflicting controllers.
    time.sleep(1.0)
    if node.count_publishers("/joint_states") or node.count_publishers("/wrist_camera/depth"):
        raise RuntimeError("The ROS domain is in use. Choose an unused ROS_DOMAIN_ID.")
    command = [
        "ros2", "launch", "visual_grasping", "interactive.launch.py",
        f"config:={config}", "evaluation:=true",
        f"motion_tests:={str(motion_tests).lower()}",
        f"strategy:={settings['control_strategy']}",
        f"camera_model:={settings.get('camera_model', 'auto')}",
    ]
    if route:
        command.append(f"route:={route}")
    if scene:
        command.append(f"scene_key:={scene}")
    directory.mkdir(parents=True)
    log = directory / "launch.log"
    with log.open("w", encoding="utf-8") as output:
        process = subprocess.Popen(command, start_new_session=True, stdout=output, stderr=subprocess.STDOUT)
        controllers = node.create_client(ListControllers, "/controller_manager/list_controllers")
        try:
            deadline = time.monotonic() + 150.0
            while True:
                if process.poll() is not None:
                    raise RuntimeError(f"Launch exited before the trial. See {log}.")
                publishers = node.count_publishers("/visual_grasping/evaluation/free_joint_states")
                if publishers > 1:
                    raise RuntimeError("Multiple simulators are publishing evaluation poses.")
                missing = pending_service(node, settings["pipeline"]) if publishers else "simulation poses"
                if not missing:
                    # Free-body poses can arrive before the gripper spawner finishes.
                    # A strict reset can only deactivate controllers that are active.
                    missing = "controller manager"
                    if controllers.service_is_ready():
                        response = service(node, controllers, ListControllers.Request())
                        active = {item.name for item in response.controller if item.state == "active"}
                        required = {"nova5_group_controller", "gripper_controller"}
                        if required <= active:
                            break
                        missing = ", ".join(sorted(required - active))
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"Timed out waiting for {missing}. See {log}.")
                rclpy.spin_once(node, timeout_sec=0.4)
            yield Evaluation(node, ET.parse(settings["scene"]).getroot())
        finally:
            node.destroy_client(controllers)
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=10)


def trials(settings, names, conditions):
    """Match interactive prompts to evaluation layouts without passing truth to the task."""
    cases = read_cases(settings["cases"], names, ET.parse(settings["scene"]).getroot())
    for target in settings["targets"]:
        query = {k: target[k] for k in ("text", "pixel_uv", "box_xyxy") if k in target}
        matches = [c for c in cases if c["query"] == query and c["expected"] == target["name"]]
        if len(matches) != 1:
            raise ValueError(f"Expected one evaluation case for {target['name']} and {query}.")
        for condition in conditions:
            shift = [0., .020] if condition == "shift_y20" else None
            yield target, matches[0], condition, shift


def summarize(route, scene, name, condition, result):
    """Separate task completion, verified target motion, tracking, and physical success."""
    task = result["task"]
    candidate = task.get("candidate", {})
    tracking = task.get("tracking", {})
    samples = tracking.get("samples", [])
    correction = None
    if "approach_error_m" in task and "seed_tcp" in tracking:
        correction = (candidate["planned_tcp"][1][3] - tracking["seed_tcp"][1][3]) * 1000
    confirmed = result.get("motion_confirmed")
    outcome = "success" if result["success"] else task.get("stage", "process")
    if task.get("success") and not result["success"]:
        outcome = "physics"
    if confirmed is False and (result.get("instrumented") or result.get("shift")
                               or result.get("base_motion") or task.get("success")):
        outcome = "motion_unconfirmed"
    unavailable = outcome in ("motion_unconfirmed", "process", "initialization", "setup")
    error = task.get("error", "")
    return {
        "route": route, "scene": scene, "target": name, "condition": condition,
        "strategy": task.get("control_strategy"), "retargets": tracking.get("retargets"),
        "refinement_attempts": task.get("refinement", {}).get("attempts", 0),
        "adjustment": candidate.get("adjustment"), "watchdog_holds": tracking.get("watchdog_holds"),
        "servo_commands": tracking.get("servo_commands"), "handoff_mm": tracking.get("handoff_mm"),
        "mpc_commands": len(tracking["mpc_steps"]) if "mpc_steps" in tracking else None,
        "direct_actions": len(tracking["direct_paths"]) if "direct_paths" in tracking else None,
        "servo_endpoint_mm": tracking.get("servo_endpoint_mm"),
        "generator": task.get("generator"), "tracker": task.get("target_tracker"),
        "lifted": result["lifted"], "placed": result["placed"],
        "success": result["success"], "outcome": outcome, "motion_completed": task.get("success", False),
        "shift_confirmed": confirmed if condition == "shift_y20" else None,
        "motion_confirmed": confirmed, "status": "unavailable" if unavailable else "scored",
        "candidates": task.get("candidates"), "selected": candidate.get("index"),
        "frames": len(samples), "stale": sum(s["stale"] for s in samples),
        "lost": sum(s["state"] == "lost" for s in samples),
        "recovered": sum(s["state"] == "recovered" for s in samples),
        "replans": tracking.get("replans"), "pauses": tracking.get("pauses"),
        "tcp_dy_mm": round(correction, 2) if correction is not None else None,
        "lift_mm": round(result["lift_m"] * 1000, 2),
        "placement_mm": round(result["placement_error_m"] * 1000, 2),
        "height_error_mm": round(result["final_height_error_m"] * 1000, 2),
        "wrong_picks": len(result["wrong_picks"]), "disturbances": len(result["disturbed_objects"]),
        "seconds": task.get("wall_seconds"), "error": error.splitlines()[0][:160] if error else "",
    }


def compare(args, route, scene):
    """Run all paired trials for one scene, persisting each result before the next reset."""
    settings = load_interactive(args.config, route=route, scene=scene, strategy=args.strategy)
    settings["camera_model"] = resolve_camera_model(
        ET.parse(settings["scene"]).getroot(), args.camera_model or settings.get("camera_model", "auto"))
    if args.target:
        settings["targets"] = [t for t in settings["targets"] if t["name"] == args.target]
        if not settings["targets"]:
            raise ValueError(f"Unknown target {args.target} for scene {scene}.")
    pipeline = settings["pipeline"]
    if args.shift_on_servo and settings["control_strategy"] not in SERVO_STRATEGIES:
        raise ValueError("--shift-on-servo requires a Servo strategy.")
    if pipeline["target_selector"] != "sam3":
        raise ValueError("Paired trials require SAM 3 prompts.")
    if pipeline["grasp_generator"] == "preset":
        tool = tool_dimensions(ET.parse(settings["scene"]).getroot())
        libraries = library_directory(pipeline["preset"]["directory"], tool)
        for target in settings["targets"]:
            library = libraries / f"{target['mesh']}.yaml"
            if not library.is_file():
                raise FileNotFoundError(f"Save a reviewed library first: {library}")
    group = args.group / route / scene
    print(f"Starting {args.strategy} / {route} / {scene}", flush=True)
    node = rclpy.create_node("visual_grasp_comparison")
    try:
        with simulation(node, args.config, route, scene, settings, group, motion_tests=True) as evaluation:
            for target, case, condition, shift in trials(settings, set(evaluation.start_z), args.condition):
                name = target["name"]
                directory = group / name / condition
                evaluation.prepare(case["poses"])
                result = evaluation.attempt(
                    settings["scene"], pipeline["grasp_generator"], directory, case,
                    tracker=pipeline["target_tracker"], mesh=target.get("mesh"), shift=shift,
                    library=None, config=settings["pipeline_config"], strategy=settings["control_strategy"],
                    shift_on_servo=args.shift_on_servo,
                    base_motion=condition if condition in BASE_PROFILES else None,
                )
                report = {**case, "camera_model": settings["camera_model"], "requested_shift_xy_m": shift, **result}
                (directory / "evaluation.json").write_text(
                    json.dumps(report, indent=2) + "\n", encoding="utf-8"
                )
                row = summarize(route, scene, name, condition, result)
                row["camera_model"] = settings["camera_model"]
                row["strategy"] = args.strategy
                print(f"{name} / {condition}: {row['outcome']} | lift {row['lift_mm']} mm | "
                      f"placement {row['placement_mm']} mm", flush=True)
                yield row
    finally:
        node.destroy_node()


def run_matrix(args, routes, scenes):
    """Flush the score of each completed trial even if a later launch fails."""
    scores = []
    with (args.output / "summary.csv").open("w", encoding="utf-8", newline="") as output:
        writer = None
        for strategy in args.strategy:
            trial = copy(args)
            trial.strategy = strategy
            trial.group = args.output / strategy if len(args.strategy) > 1 else args.output
            for route in routes:
                for scene in scenes:
                    for row in compare(trial, route, scene):
                        if writer is None:
                            writer = csv.DictWriter(output, fieldnames=list(row))
                            writer.writeheader()
                        writer.writerow(row)
                        output.flush()
                        scores.append(row)
    for strategy, result in write_report(args.output).items():
        print(f"{strategy}: lifted {result['lifted']}/{result['scored']}, "
              f"placed {result['success']}/{result['scored']}, unavailable {result['unavailable']}")
    return 0 if scores and all(row["success"] for row in scores) else 1


def main():
    """Run the complete matrix by default or restrict it to a route or scene."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("src/visual_grasping/config/interactive.yaml"))
    parser.add_argument("--shift-on-servo", action="store_true",
                        help="Start continuous translation during the Servo segment.")
    parser.add_argument("--strategy", type=canonical_strategy, choices=STRATEGIES, nargs="+", default=MPC_STRATEGIES,
                        help="Run these controllers in order. Defaults to the three MPC strategies.")
    parser.add_argument("--target", help="Restrict a named scene to one target.")
    parser.add_argument("--condition", choices=CONDITIONS, nargs="+",
                        help="Run a subset of the five motion conditions.")
    parser.add_argument("--camera-model", choices=CAMERA_MODELS, help="Override the wrist camera model.")
    parser.add_argument("--route", default="preset", help="Perception route (default: preset).")
    parser.add_argument("--scene", help="Run only this scene from the session YAML.")
    parser.add_argument("--output", type=Path, default=Path("results/visual_grasping") /
                        datetime.now().strftime("routes_%Y%m%d_%H%M%S"))
    args = parser.parse_args()
    if args.target and not args.scene:
        parser.error("--target requires --scene.")
    if args.shift_on_servo:
        if any(item not in SERVO_STRATEGIES for item in args.strategy):
            parser.error("--shift-on-servo requires a Servo strategy.")
        args.condition = args.condition or ("static", "shift_y20")
        if any(item in BASE_PROFILES for item in args.condition):
            parser.error("--shift-on-servo is only available for target translation.")
    args.condition = args.condition or CONDITIONS
    for items in (args.strategy, args.condition):
        if len(set(items)) != len(items):
            parser.error("Select each strategy and condition only once.")
    settings = session_settings(args.config)
    for key in ("route", "scene"):
        choices = settings.get(key + "s", {})
        value = getattr(args, key)
        if not isinstance(choices, dict) or not choices or (value and value not in choices):
            parser.error(f"Expected a named {key} in {list(choices)}.")
        if any(not isinstance(k, str) or Path(k).name != k or k in ("", "..") for k in choices):
            parser.error(f"Expected simple names for {key} keys.")
    if args.output.exists():
        parser.error(f"Use a new results directory: {args.output}")
    args.output.mkdir(parents=True)
    print(f"Results: {args.output}", flush=True)
    rclpy.init()
    try:
        return run_matrix(args, [args.route] if args.route else settings["routes"],
                          [args.scene] if args.scene else settings["scenes"])
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
