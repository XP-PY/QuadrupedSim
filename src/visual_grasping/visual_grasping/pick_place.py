#!/usr/bin/env python3
"""Run or replay one visual pick-and-place attempt."""

import argparse
from functools import partial
import json
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.parameter import Parameter
from tf2_ros import TransformException

from visual_grasping.configuration import load_config
from visual_grasping.interfaces import GraspCandidate, Observation, TargetQuery
from visual_grasping.perception.geometry import estimate_target_bounds
from visual_grasping.perception.grasp_generation import GraspGenerator, GraspGenX, TopDown
from visual_grasping.perception.rgbd import Camera, transform_matrix
from visual_grasping.perception.target_selection import DepthCluster, Sam3Selector, TargetSelector
from visual_grasping.planning_execution.candidate_checks import (
    foreground_clear, grasp_options, offset,
)
from visual_grasping.planning_execution.executor import RosActions
from visual_grasping.planning_execution.planner import (
    FLANGE, JOINTS, TARGET, MoveItPlanner, NoPlan, collision_box, translated,
)
from visual_grasping.simulation import numbers, tool_dimensions


_TARGET_SELECTORS = {"depth_cluster": DepthCluster, "sam3": Sam3Selector}


def static_geometry(scene, frame):
    """Read the known table and obstacle collision geometry from the scene."""
    for name in ("tabletop", "obstacle"):
        geom = scene.find(f"worldbody/geom[@name='{name}']")
        yield collision_box(name, frame, 2 * numbers(geom, "size", ""),
                            translated(numbers(geom, "pos", "0 0 0")))


def save_inputs(directory, observation, candidates, *, target_points_m, non_target_points_m):
    """Save replayable observations, geometry, and ranked candidates."""
    directory.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        directory / "observation.npz", rgb=observation.rgb, depth_m=observation.depth_m,
        intrinsics=observation.intrinsics, stamp_ns=observation.stamp_ns, frame=observation.frame,
        planning_frame=observation.planning_frame, planning_from_camera=observation.planning_from_camera,
        target_points_m=target_points_m, scene_points_m=non_target_points_m,
    )
    records = [
        {"pose": grasp.pose.tolist(), "frame": grasp.frame, "stamp_ns": grasp.stamp_ns,
         "score": grasp.score, "opening_m": grasp.opening_m, "source": grasp.source}
        for grasp in candidates
    ]
    (directory / "candidates.json").write_text(json.dumps(records, indent=2) + "\n", encoding="utf-8")


def load_observation(path):
    """Restore the stamped RGB-D frame and capture-time transform."""
    with np.load(path, allow_pickle=False) as data:
        return Observation(data["rgb"], data["depth_m"], data["intrinsics"],
                           int(data["stamp_ns"]), str(data["frame"]),
                           str(data["planning_frame"]), data["planning_from_camera"])


def carry_poses(pose, target_center_m, placement, config):
    """Return the lift, transfer, and release TCP poses with fixed orientation."""
    lift = (0.0, 0.0, config["lift_m"])
    placed = offset(pose, np.r_[placement - target_center_m[:2], config["placement_clearance_m"]])
    return offset(pose, lift), offset(placed, lift), placed


def plan_pick(planner, start, candidate, pregrasp, world_object, carry, *, center_m, size_m):
    """Verify approach and held-object paths before committing to one candidate."""
    planner.finger_contact(False)
    travel = planner.pose_to(pregrasp, start)
    planner.finger_contact(True)
    descend = planner.straight_to(candidate.pose, planner.endpoint(start, travel))
    state = planner.endpoint(start, descend)
    planner.attach(planner.flange_pose(candidate.pose), center_m=center_m, size_m=size_m)
    try:
        for pose in carry:
            trajectory = planner.straight_to(pose, state)
            state = planner.endpoint(state, trajectory)
    finally:
        planner.remove()
        planner.apply(objects=[world_object])
    return travel, descend


def run(node, scene, config, args, report, query: TargetQuery):
    """Run the requested stages and record which stage succeeded or failed."""
    def stage(name):
        """Record task progress for diagnosis against the evaluation telemetry."""
        report["stage"] = name
        report.setdefault("stage_clock_ns", {})[name] = node.get_clock().now().nanoseconds
        node.get_logger().info(f"Stage: {name}.")

    tool = tool_dimensions(scene)
    support_z_m = float(config["support_z_m"])
    source = config["grasp_generator"]
    generator_factory = {
        "graspgenx": partial(GraspGenX, config, tool),
        "top_down": partial(TopDown, support_z_m),
    }[source]
    generator: GraspGenerator = generator_factory()
    report["generator"] = source
    camera = None if args.observation else Camera(node)
    planner = None
    executor = None
    if not args.infer_only:
        stage("setup")
        planner = MoveItPlanner(node, config, tool)
        planner.remove()
        planner.setup_scene(static_geometry(scene, planner.frame))
        observe = numbers(scene.find("keyframe/key[@name='observe']"), "qpos", "")[:len(JOINTS)]
        if not args.plan_only:
            executor = RosActions(node, tool)
            stage("observe")
            state = planner.state()
            if executor.measure(state) < tool["max_gap_m"] - 0.002:
                executor.grip(tool["max_gap_m"])
            positions = dict(zip(state.joint_state.name, state.joint_state.position))
            if max(abs(positions[name] - target) for name, target in zip(JOINTS, observe)) > 0.016:
                executor.move(planner.joints_to(observe, state))

    stage("perception")
    required_after = node.get_clock().now().nanoseconds
    observation = (load_observation(args.observation) if args.observation else
                   camera.capture(config["planning_frame"], required_after))
    selector: TargetSelector = _TARGET_SELECTORS[config["target_selector"]](config)
    target = selector.select(observation, query)
    target_mask = target.mask_for_points(observation)
    scene_points_m = observation.scene_points_m
    target_points_m = scene_points_m[target_mask]
    non_target_points_m = scene_points_m[~target_mask]
    center_m, size_m = estimate_target_bounds(target_points_m, support_z_m)
    report["target_center_m"] = center_m.tolist()
    report["target_size_m"] = size_m.tolist()
    stage("generation")
    if args.candidates:
        records = json.loads(args.candidates.read_text(encoding="utf-8"))
        candidates = [GraspCandidate(**{**record, "pose": np.asarray(record["pose"])})
                      for record in records]
    else:
        candidates = generator.generate(target, observation)
    report["candidates"] = len(candidates)
    if args.output:
        save_inputs(args.output, observation, candidates, target_points_m=target_points_m,
                    non_target_points_m=non_target_points_m)
    if not candidates:
        raise RuntimeError("The grasp generator returned no usable candidates.")
    if args.infer_only:
        stage("inference_complete")
        return

    stage("pick_planning")
    world_object = collision_box(TARGET, planner.frame, size_m, translated(center_m))
    planner.apply(objects=[world_object])
    placement = numbers(scene.find("worldbody/geom[@name='placement_marker']"), "pos", "")[:2]
    start = planner.state()
    reasons = []
    for index, candidate, opening, pregrasp in grasp_options(
        candidates, center_m, observation, tool, config
    ):
        if not foreground_clear(non_target_points_m, candidate.pose, pregrasp, tool, support_z_m):
            reasons.append(f"{index}: observed foreground obstructs the jaws")
            continue
        carry = carry_poses(candidate.pose, center_m, placement, config)
        try:
            travel, descend = plan_pick(planner, start, candidate, pregrasp, world_object, carry,
                                        center_m=center_m, size_m=size_m)
        except NoPlan as error:
            reasons.append(f"{index}: {error}")
            continue
        report["candidate"] = {
            "index": index, "score": candidate.score, "source": candidate.source,
            "planned_tcp": candidate.pose.tolist(),
        }
        break
    else:
        report["rejected_candidates"] = reasons
        raise RuntimeError("No grasp candidate had a complete pick-and-place path. " + "; ".join(reasons))
    report["rejected_candidates"] = reasons
    if args.plan_only:
        planner.finger_contact(False)
        planner.remove()
        stage("planning_complete")
        return

    stage("approach")
    if abs(executor.measure(start) - opening) > 0.002:
        executor.grip(opening)
    executor.move(travel)
    executor.move(descend)
    flange = camera.buffer.lookup_transform(planner.frame, FLANGE, rclpy.time.Time())
    measured = transform_matrix(flange) @ planner.flange_from_tcp
    report["approach_error_m"] = float(np.linalg.norm(measured[:3, 3] - candidate.pose[:3, 3]))
    stage("grip")
    gap = executor.close(opening)
    report["measured_gap_m"] = gap
    if gap <= tool["min_gap_m"] + 0.003:
        raise RuntimeError("The fingers closed to their empty-gripper limit.")
    tf = camera.buffer.lookup_transform(planner.frame, FLANGE, rclpy.time.Time())
    planner.attach(transform_matrix(tf), center_m=center_m, size_m=size_m)

    stage("lift")
    lifted, above_placement, placed = carry
    executor.move(planner.straight_to(lifted, planner.state()))
    state = planner.state()
    report["gap_after_lift_m"] = executor.measure(state)
    if report["gap_after_lift_m"] <= tool["min_gap_m"] + 0.003:
        raise RuntimeError("The measured finger gap indicates the object slipped during lift.")

    stage("transfer")
    executor.move(planner.straight_to(above_placement, state))
    state = planner.state()
    report["gap_after_transfer_m"] = executor.measure(state)
    if report["gap_after_transfer_m"] <= tool["min_gap_m"] + 0.003:
        raise RuntimeError("The measured finger gap indicates the object slipped during transfer.")
    stage("place")
    executor.move(planner.straight_to(placed, state))
    executor.grip(tool["max_gap_m"])
    planner.remove()
    released = collision_box(TARGET, planner.frame, size_m, translated(np.r_[placement, center_m[2]]))
    planner.apply(objects=[released])
    executor.move(planner.straight_to(above_placement, planner.state()))
    planner.finger_contact(False)
    stage("pick_place_complete")


def main():
    """Select a pipeline configuration and report one bounded attempt."""
    parser = argparse.ArgumentParser(description=__doc__)
    share = Path(get_package_share_directory("visual_grasping"))
    parser.add_argument("--config", type=Path, default=share / "config/tabletop.yaml")
    parser.add_argument("--scene", type=Path, default=Path("sim/scenes/nova5_tabletop/scene.xml"))
    parser.add_argument("--target-selector", choices=_TARGET_SELECTORS, help="Override the target selector.")
    parser.add_argument("--target-text", help="Short phrase identifying the object to grasp.")
    parser.add_argument("--target-pixel", type=int, nargs=2, metavar=("U", "V"), help="Positive target pixel.")
    parser.add_argument("--target-box", type=int, nargs=4, metavar=("LEFT", "TOP", "RIGHT", "BOTTOM"),
                        help="Target box in original image pixel coordinates.")
    parser.add_argument("--generator", choices=("graspgenx", "top_down"))
    parser.add_argument("--output", type=Path, help="Directory for captured data and the result.")
    parser.add_argument("--observation", type=Path, help="Replay a stored observation.npz.")
    parser.add_argument("--candidates", type=Path, help="Replay matching saved candidates.")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--plan-only", action="store_true", help="Plan an approach without moving the arm.")
    modes.add_argument("--infer-only", action="store_true", help="Record candidates without moving the robot.")
    args = parser.parse_args()
    if args.observation and not (args.plan_only or args.infer_only):
        parser.error("Recorded observations are accepted only for inference or planning.")
    if args.candidates and not args.observation:
        parser.error("Replaying candidates also requires their recorded observation.")

    try:
        config = load_config(args.config)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    if args.target_selector:
        config["target_selector"] = args.target_selector
    if args.generator:
        config["grasp_generator"] = args.generator
    query = TargetQuery(
        text=args.target_text,
        pixel_uv=tuple(args.target_pixel) if args.target_pixel is not None else None,
        box_xyxy=tuple(args.target_box) if args.target_box is not None else None,
    )
    scene = ET.parse(args.scene).getroot()
    for key, supported in {"target_selector": _TARGET_SELECTORS, "planner": ("moveit",),
                           "executor": ("ros_actions",)}.items():
        if config[key] not in supported:
            parser.error(f"Unsupported {key}: {config[key]}.")
    rclpy.init()
    node = rclpy.create_node("visual_pick_place", parameter_overrides=[
        Parameter("use_sim_time", value=True)
    ])
    report = {"success": False, "stage": "initialization"}
    started = time.monotonic()
    try:
        run(node, scene, config, args, report, query)
        report["success"] = True
    except (RuntimeError, ValueError, LookupError, TransformException,
            rclpy.exceptions.ROSInterruptException) as error:
        report["error"] = str(error)
        node.get_logger().error(f"{report['stage']}: {error}")
    finally:
        report["wall_seconds"] = round(time.monotonic() - started, 3)
        if args.output:
            args.output.mkdir(parents=True, exist_ok=True)
            (args.output / "result.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(report))
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if report["success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
