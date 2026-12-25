#!/usr/bin/env python3
"""Run or replay one visual pick-and-place attempt."""

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.parameter import Parameter
from tf2_ros import TransformException

from visual_grasping.configuration import (
    CAD_TRACKERS, STRATEGIES, TABLETOP_DIR, TRACKERS, canonical_strategy, load_config, select_strategy,
)
from visual_grasping.configuration import approach_reaches_grasp, force_closure
from visual_grasping.interfaces import GraspCandidate, Observation, TargetQuery
from visual_grasping.perception.geometry import estimate_target_bounds
from visual_grasping.perception.grasp_generation import GRASP_GENERATORS, GraspGenerator
from visual_grasping.perception.rgbd import Camera, transform_matrix
from visual_grasping.perception.scene_obstacles import obstacle_boxes, registered_target, tabletop_target
from visual_grasping.perception.target_selection import DepthCluster, Sam3Selector, TargetSelector
from visual_grasping.perception.target_tracking.runtime import TrackerProcess
from visual_grasping.perception.target_tracking.symmetry import preset_reference
from visual_grasping.planning_execution.candidate_checks import (
    foreground_clear, offset,
)
from visual_grasping.planning_execution.carry import (
    carry_poses, checked_gap, execute_lift, flexible_delivery, pickup, plan_transfer,
    release_transform, select_carry,
)
from visual_grasping.planning_execution.executor import RosActions
from visual_grasping.planning_execution.path import PathRanking
from visual_grasping.planning_execution.preset_refinement import pick_options
from visual_grasping.planning_execution.preset_reselection import candidate_record, switch_preset
from visual_grasping.planning_execution.planner import (
    FLANGE, JOINTS, TARGET, MoveItPlanner, NoPlan, collision_box, translated,
)
from visual_grasping.planning_execution.control_strategies import Approach, Pick, execute_approach
from visual_grasping.planning_execution.target_mesh import TargetMesh
from visual_grasping.evaluation.protocol import bin_boxes, marker_name, placement_xy
from visual_grasping.simulation import numbers, tool_dimensions
from visual_grasping.tool_geometry import library_directory


_TARGET_SELECTORS = {"depth_cluster": DepthCluster, "sam3": Sam3Selector}


def static_geometry(scene, frame):
    """Expose the mount, supports, obstacle and imported bin collisions to MoveIt."""
    for name, center, half in bin_boxes(scene):
        yield collision_box(name, frame, 2 * half, translated(center))
    for geom in scene.findall("worldbody/geom"):
        name = geom.get("name", "")
        if name not in ("tabletop", "arm_pedestal", "obstacle") and not name.startswith("bin_"):
            continue
        yield collision_box(name, frame, 2 * numbers(geom, "size", ""),
                            translated(numbers(geom, "pos", "0 0 0")))


def without_bin_walls(scene, points):
    """Exclude known tray walls from clustering to avoid one box enclosing a whole bin."""
    for _, center, half in bin_boxes(scene):
        points = points[np.any(np.abs(points - center) > half + 0.004, axis=1)]
    for geom in scene.findall("worldbody/geom"):
        if geom.get("name", "").startswith("bin_"):
            delta = np.abs(points - numbers(geom, "pos", ""))
            points = points[np.any(delta > numbers(geom, "size", "") + 0.004, axis=1)]
    return points


def save_inputs(directory, observation, candidates, target_mask, *, registration_mask=None):
    """Save the planning split and the independent pre-registration mask for replay."""
    directory.mkdir(parents=True, exist_ok=True)
    image_mask = np.zeros_like(observation.valid_depth_mask)
    image_mask[observation.valid_depth_mask] = target_mask
    points = observation.scene_points_m
    extra = {}
    if registration_mask is not None:
        seed_mask = np.zeros_like(image_mask)
        seed_mask[observation.valid_depth_mask] = registration_mask
        extra["registration_image_mask"] = seed_mask
    np.savez_compressed(
        directory / "observation.npz", rgb=observation.rgb, depth_m=observation.depth_m,
        intrinsics=observation.intrinsics, stamp_ns=observation.stamp_ns, frame=observation.frame,
        planning_frame=observation.planning_frame, planning_from_camera=observation.planning_from_camera,
        target_image_mask=image_mask, target_points_m=points[target_mask],
        # Keep the legacy key for the observed background in saved recordings.
        scene_points_m=points[~target_mask], **extra,
    )
    records = [
        {"pose": grasp.pose.tolist(), "frame": grasp.frame, "stamp_ns": grasp.stamp_ns,
         "score": grasp.score, "opening_m": grasp.opening_m, "source": grasp.source,
         "approach_m": grasp.approach_m}
        for grasp in candidates
    ]
    (directory / "candidates.json").write_text(json.dumps(records, indent=2) + "\n", encoding="utf-8")


def load_observation(path):
    """Restore the stamped RGB-D frame and capture-time transform."""
    with np.load(path, allow_pickle=False) as data:
        return Observation(data["rgb"], data["depth_m"], data["intrinsics"],
                           int(data["stamp_ns"]), str(data["frame"]),
                           str(data["planning_frame"]), data["planning_from_camera"])


def plan_pick(planner, start, candidate, pregrasp, world_object, carry, *, center_m, size_m, tracked, mesh=None):
    """Verify approach and the required pickup segments before selecting a grasp."""
    planner.finger_contact(False)
    if planner.goal_options:
        travel = planner.segment("grasp", candidate.pose, start, preflight=True,
                                 scale=planner.goal_options["approach_scale"])
        route = check_carry(planner, planner.endpoint(start, travel), candidate.pose, world_object,
                            carry, center_m=center_m, size_m=size_m, mesh=mesh)
        return travel, None, route
    travel = planner.segment("pregrasp", pregrasp, start, tracked=tracked, preflight=True)
    descend, route = plan_finish(planner, planner.endpoint(start, travel), candidate, world_object, carry,
                                 center_m=center_m, size_m=size_m, mesh=mesh)
    return travel, descend, route


def plan_finish(planner, start, candidate, world_object, carry, *, center_m, size_m, mesh=None):
    """Check insertion and the configured carry segments from a pregrasp state."""
    planner.finger_contact(True)
    descend = planner.segment("descent", candidate.pose, start, preflight=True)
    state = planner.endpoint(start, descend)
    route = check_carry(planner, state, candidate.pose, world_object, carry,
                        center_m=center_m, size_m=size_m, mesh=mesh)
    return descend, route


def check_carry(planner, state, grasp_pose, world_object, carry, *, center_m, size_m, mesh=None):
    """Check closure and transport from a grasp state, then restore the world object."""
    planner.check_closure(state, preflight=True)
    planner.attach(planner.flange_pose(grasp_pose), center_m=center_m, size_m=size_m, mesh=mesh)
    try:
        return select_carry(planner, state, carry)
    finally:
        planner.remove()
        planner.apply(objects=[world_object])


def run(node, scene, config, args, report, query: TargetQuery, *, observer=None, on_stage=None):
    """Run one attempt and optionally expose intermediate results without changing planning."""
    started = time.monotonic()
    stages = []

    def timed_stage(name):
        """Measure elapsed wall time even if the simulation clock pauses."""
        stages.append((name, time.monotonic()))
        if on_stage:
            on_stage(name)

    try:
        with ExitStack() as workers:
            return _attempt(node, scene, config, args, report, query, observer, timed_stage, workers)
    finally:
        timings = {}
        end = time.monotonic()
        for name, begin in reversed([("initialization", started), *stages]):
            timings[name] = round(timings.get(name, 0.0) + end - begin, 5)
            end = begin
        report["stage_seconds"] = timings


def _attempt(node, scene, config, args, report, query, observer, on_stage, workers):
    """Use one registration for both preset generation and monitored execution."""
    def stage(name):
        """Record task progress for diagnosis against the evaluation telemetry."""
        report["stage"] = name
        report.setdefault("stage_clock_ns", {})[name] = node.get_clock().now().nanoseconds
        node.get_logger().info(f"Stage: {name}.")
        if on_stage:
            on_stage(name)

    tool = tool_dimensions(scene)
    support_z_m = float(config["support_z_m"])
    source = config["grasp_generator"]
    report["generator"] = source
    report["target_tracker"] = config["target_tracker"]
    report["control_strategy"] = config["control_strategy"]
    tracked = config["control_strategy"] != "open_loop"
    registration = None
    mesh = args.mesh or "target"
    if source == "preset" and not args.candidates:
        if config["target_tracker"] not in CAD_TRACKERS:
            raise ValueError("Preset generation requires a CAD tracker.")
        settings = yaml.safe_load(config["tracking_config"].read_text(encoding="utf-8"))
        if mesh not in settings["foundationpose"]["meshes"]:
            raise ValueError("The preset mesh must be in foundationpose.meshes.")
        directory = library_directory(config["preset"]["directory"], tool)
        library = getattr(args, "library", None) or directory / f"{mesh}.yaml"
        if not library.is_file():
            raise FileNotFoundError(f"Save a reviewed library first: {library}")
    report["target_selector"] = config["target_selector"]
    report["query"] = {"text": query.text, "pixel_uv": query.pixel_uv, "box_xyxy": query.box_xyxy}
    if query.fallback_text:
        report["query"]["fallback_text"] = query.fallback_text
    camera = None if args.observation else Camera(node)
    placed_boxes = [(np.asarray(box[:3]), np.asarray(box[3:])) for box in getattr(args, "placed_box", ())]
    planner = None
    executor = None
    if not args.infer_only:
        stage("setup")
        planner = MoveItPlanner(node, config, tool, report)
        planner.remove()
        planner.setup_scene(static_geometry(scene, planner.frame))
        # Protect previous deposits even while returning to the observation pose.
        if placed_boxes:
            planner.replace_obstacles(placed_boxes)
        observe = numbers(scene.find("keyframe/key[@name='observe']"), "qpos", "")[:len(JOINTS)]
        if not args.plan_only:
            executor = RosActions(node, tool)
            if force_closure(config):
                executor.enable_contact(config["ik_interp_mpc"], report, workers)
            stage("observe")
            state = planner.state()
            if executor.measure(state) < tool["max_gap_m"] - 0.002:
                executor.grip(tool["max_gap_m"])
                state = planner.state()
            report["observation_gap_m"] = executor.require_open(state)
            positions = dict(zip(state.joint_state.name, state.joint_state.position))
            if max(abs(positions[name] - target) for name, target in zip(JOINTS, observe)) > 0.016:
                executor.move(planner.joints_to(observe, state))

    stage("perception")
    required_after = node.get_clock().now().nanoseconds
    observation = (load_observation(args.observation) if args.observation else
                   camera.capture(config["planning_frame"], required_after))
    selector: TargetSelector = _TARGET_SELECTORS[config["target_selector"]](config)
    report["capture_ns"] = observation.stamp_ns
    selected = None
    started = time.monotonic()
    try:
        selected = selector.select(observation, query)
    finally:
        report["selection_seconds"] = round(time.monotonic() - started, 5)
        if args.output:
            # Preserve the raw mask before support-plane and depth filtering, even on misses.
            args.output.mkdir(parents=True, exist_ok=True)
            np.savez(args.output / "selection.npz", rgb=observation.rgb, depth_m=observation.depth_m,
                     stamp_ns=observation.stamp_ns, planning_from_camera=observation.planning_from_camera,
                     mask=(selected.image_mask if selected is not None and selected.image_mask is not None
                           else np.empty((0, 0), dtype=bool)))
    target = tabletop_target(observation, selected, support_z_m)
    registration_mask = None
    if source == "preset" and not args.candidates:
        stage("registration")
        registration_mask = target.mask_for_points(observation)
        worker = workers.enter_context(TrackerProcess(settings, mesh, args.scene, config["target_tracker"]))
        raw = worker.initialize(observation, target)
        tolerance = settings["approach"]["position_tolerance_m"]
        seed, symmetry, axial_check = preset_reference(config, mesh, worker, raw, tolerance)
        registration = (worker, seed)
        config = dict(config, preset_seed=seed, preset_object=mesh, preset_path=library,
                      preset_symmetry=symmetry, preset_mesh=settings["foundationpose"]["meshes"][mesh],
                      preset_position_tolerance_m=tolerance,
                      check_axial_contacts=axial_check is not None and axial_check["eligible"])
        report["preset"] = {
            "object_id": mesh, "symmetry": symmetry,
            "raw_planning_from_object": raw.planning_from_reference.tolist(),
            "planning_from_object": seed.planning_from_reference.tolist(),
        }
        if axial_check is not None:
            report["preset"]["axial_check"] = axial_check
        target = registered_target(observation, seed, support_z_m,
                                   config["preset"]["surface_tolerance_m"], worker.surface_mask)

    # Every planning consumer must use the same partition, including the
    # foreground sweep, reselection and the initial MoveIt obstacle boxes.
    target_mask = target.mask_for_points(observation)
    if registration_mask is not None:
        report["cad_surface"] = {
            "tolerance_m": config["preset"]["surface_tolerance_m"],
            "initial_points": int(registration_mask.sum()),
            "matched_points": int(target_mask.sum()),
            "added_points": int((target_mask & ~registration_mask).sum()),
            "returned_points": int((registration_mask & ~target_mask).sum()),
        }
    points = observation.scene_points_m
    non_target_points_m = points[~target_mask]
    center_m, size_m = estimate_target_bounds(points[target_mask], support_z_m)
    obstacles = obstacle_boxes(without_bin_walls(scene, non_target_points_m), center_m, size_m,
                               config, registered=registration is not None)
    if observer:
        observer.perception(observation, target_mask, obstacles)
    report["obstacles"] = [
        {"center_m": center.tolist(), "size_m": size.tolist()} for center, size in obstacles
    ]
    report["target_center_m"] = center_m.tolist()
    report["target_size_m"] = size_m.tolist()
    stage("generation")
    if args.candidates:
        records = json.loads(args.candidates.read_text(encoding="utf-8"))
        candidates = [GraspCandidate(**{**record, "pose": np.asarray(record["pose"])})
                      for record in records]
    else:
        generator: GraspGenerator = GRASP_GENERATORS[source](config, tool)
        candidates = generator.generate(target, observation)
    report["candidates"] = len(candidates)
    if observer:
        observer.candidates(candidates)
    if args.output:
        save_inputs(args.output, observation, candidates, target_mask, registration_mask=registration_mask)
    if not candidates:
        raise RuntimeError("The grasp generator returned no usable candidates.")
    if args.infer_only:
        stage("inference_complete")
        return

    stage("pick_planning")
    planner.replace_obstacles([*placed_boxes, *obstacles])
    cad = None
    if registration is not None:
        cad = TargetMesh.load(config["preset_mesh"], args.scene, seed.planning_from_reference, support_z_m)
        report["target_collision"] = {
            "type": "mesh", "parts": len(cad.meshes),
            "support_shift_m": float(cad.supported_pose()[2, 3] - cad.transform[2, 3]),
        }
    else:
        report["target_collision"] = {"type": "box"}
    world_object = (cad.world_object(planner.frame) if cad is not None else
                    collision_box(TARGET, planner.frame, size_m, translated(center_m)))
    planner.apply(objects=[world_object])
    placement = placement_xy(scene, getattr(args, "placement_zone", None))
    report["placement_xy_m"] = placement.tolist()
    start = planner.state()
    reasons = []
    report["planning_attempts"] = 0
    report["foreground_rejections"] = 0
    ranking = PathRanking(planner, config, observation, cad, report)
    for index, candidate, opening, pregrasp, change in pick_options(
        candidates, center_m, observation, tool, config, args.scene, reasons, report, ranking=ranking
    ):
        label = f"{index} {change}" if change else str(index)
        if not foreground_clear(non_target_points_m, candidate.pose, pregrasp, tool, support_z_m,
                                opening_m=opening):
            report["foreground_rejections"] += 1
            reasons.append(f"{label}: observed foreground obstructs the jaws")
            continue
        if not ranking.allow(change):
            break
        routes = carry_poses(candidate.pose, center_m, placement, config)
        try:
            report["planning_attempts"] += 1
            planner.mark_candidate(index, change)
            approach_start = planner.with_opening(start, opening, tool)
            travel, descend, carry = plan_pick(
                planner, approach_start, candidate, pregrasp, world_object, routes,
                center_m=center_m, size_m=size_m, tracked=tracked, mesh=cad,
            )
        except NoPlan as error:
            reasons.append(f"{label}: {error}")
            continue
        choice = index, candidate, opening, pregrasp, change, travel, descend, carry
        if ranking.consider(index, change, choice, approach_start, (travel, descend)):
            break
    if ranking.best is None:
        report["rejected_candidates"] = reasons
        raise RuntimeError("No grasp candidate had a complete pick-and-place path. " + "; ".join(reasons))
    index, candidate, opening, pregrasp, change, travel, descend, carry = ranking.best
    planner.mark_candidate(index, change)
    report["candidate"] = candidate_record(index, candidate, opening, change)
    report["initial_lift"] = carry.record()
    if observer:
        observer.selected(candidate)
    report["rejected_candidates"] = reasons
    if args.plan_only:
        planner.finger_contact(False)
        planner.remove()
        stage("planning_complete")
        return

    report["approach_gap_m"] = executor.require_open(planner.state())

    def finish(pick, tracked_object):
        """Preflight the remaining motions, skipping an already completed insertion."""
        at_grasp = approach_reaches_grasp(config)
        tcp = approach.measured_tcp() if at_grasp else pick.candidate.pose
        routes = carry_poses(tcp, pick.center_m, placement, config)
        state = planner.state()
        if at_grasp:
            route = check_carry(planner, state, tcp, tracked_object, routes,
                                center_m=pick.center_m, size_m=pick.size_m, mesh=pick.mesh)
            insertion = None
        else:
            insertion, route = plan_finish(planner, state, pick.candidate, tracked_object, routes,
                                           center_m=pick.center_m, size_m=pick.size_m, mesh=pick.mesh)
        if observer:
            observer.selected(pick.candidate)
        return insertion, route

    def validate_path(state, pick, tracked_object):
        """Apply the same MoveIt preflight as the initial selection."""
        poses = carry_poses(pick.candidate.pose, pick.center_m, placement, config)
        travel, descend, _ = plan_pick(
            planner, state, pick.candidate, pick.pregrasp, tracked_object, poses,
            center_m=pick.center_m, size_m=pick.size_m, tracked=True, mesh=pick.mesh,
        )
        return travel, descend

    def reselect(ctx, error):
        """Search the original CAD library using the most recent valid correction."""
        return switch_preset(ctx, error, candidates, observation, args.scene, validate_path, observer)

    def close_gripper(monitor=None):
        """Close once and timestamp the measured outcome before any post-grasp planning."""
        stage("grip")
        gap = executor.close(monitor=monitor)
        report["measured_gap_m"] = gap
        if getattr(args, "record_closure", False):
            # Signal the evaluator before lift or empty-gripper validation. No truth enters the task.
            stamp = node.get_clock().now().nanoseconds
            report["gripper_closed_ns"] = stamp
            marker = args.output / "gripper_closed.tmp"
            marker.write_text(str(stamp), encoding="ascii")
            marker.replace(args.output / "gripper_closed.ns")
            try:
                closed = camera.buffer.lookup_transform(planner.frame, FLANGE, rclpy.time.Time())
                report["closure_tcp_ns"] = rclpy.time.Time.from_msg(closed.header.stamp).nanoseconds
                report["closure_tcp"] = (transform_matrix(closed) @ planner.flange_from_tcp).tolist()
            except TransformException:
                # A missing diagnostic transform must not change the grasp outcome.
                pass
        if gap <= tool["min_gap_m"] + 0.003:
            raise RuntimeError("The fingers closed to their empty-gripper limit.")

    approach = Approach(
        planner, executor, camera, Pick(candidate, pregrasp, center_m, size_m, cad),
        (travel, descend, carry), config, tool, non_target_points_m, report, stage, finish,
        reselect=reselect if cad is not None and tracked else None, close_gripper=close_gripper,
        preflight_start=start,
    )
    corrected, carry = execute_approach(approach, observation, target, args.scene, mesh, registration)
    candidate, center_m, size_m = corrected.candidate, corrected.center_m, corrected.size_m
    report["candidate"]["planned_tcp"] = candidate.pose.tolist()
    report["target_center_m"] = center_m.tolist()
    report["target_size_m"] = size_m.tolist()
    if carry is not None:
        report["approach_error_m"] = float(np.linalg.norm(
            approach.measured_tcp()[:3, 3] - candidate.pose[:3, 3]))
        grasp_state = planner.state()
        report["preclosure_gap_m"] = executor.require_open(grasp_state)
        planner.check_closure(grasp_state, preflight=False)
        close_gripper()
    elif not report.get("contact", {}).get("stable"):
        raise RuntimeError("MPC returned without confirmed pad contact.")
    if planner.goal_options:
        planner.finger_contact(True)
    tf = camera.buffer.lookup_transform(planner.frame, FLANGE, rclpy.time.Time())
    planner.attach(transform_matrix(tf), center_m=center_m, size_m=size_m, mesh=corrected.mesh)

    stage("lift")
    routes = carry_poses(approach.measured_tcp(), center_m, placement, config)
    if routes[0].defer_transfer:
        carry = routes[0]
        state = pickup(planner, executor, routes, tool["min_gap_m"], config["ik_interp_mpc"], report)
    else:
        if carry is None:
            carry = select_carry(planner, planner.state(), routes)
        report["selected_lift"] = carry.record()
        state = execute_lift(planner, executor, carry, tool["min_gap_m"], report)

    stage("transfer")
    above_placement, placed = carry.above, carry.placed
    options = config.get("ik_interp_mpc", {})
    if carry.defer_transfer and options.get("flexible_placement"):
        marker = marker_name(getattr(args, "placement_zone", None))
        region = scene.find(f"worldbody/geom[@name='{marker}']")
        radius = min(options["placement_radius_m"], *numbers(region, "size", "")[:2])
        transfer, above_placement, placed = flexible_delivery(
            planner, state, carry, placement, radius, config["placement_clearance_m"], report)
    elif carry.defer_transfer:
        transfer, above_placement = plan_transfer(
            planner, state, carry, config["placement_clearance_m"], report)
    else:
        transfer = planner.segment("transfer", above_placement, state)
    executor.move(transfer)
    state = planner.state()
    checked_gap(executor, state, tool["min_gap_m"], report, "transfer")
    stage("place")
    executor.move(planner.segment("place", placed, state))
    executor.grip(tool["max_gap_m"])
    planner.remove()
    destination = np.asarray(report.get("release_xy_m", placement))
    delta = release_transform(center_m[:2], destination, report.get("release_yaw_deg", 0.))
    released = (corrected.mesh.moved(delta).world_object(planner.frame, np.zeros(2))
                if corrected.mesh is not None else
                collision_box(TARGET, planner.frame, size_m, delta @ translated(center_m)))
    report["released_box_m"] = [*destination.tolist(), float(center_m[2]),
                                *(np.abs(delta[:3, :3]) @ size_m).tolist()]
    planner.apply(objects=[released])
    executor.move(planner.segment("retract", above_placement, planner.state()))
    planner.finger_contact(False)
    stage("pick_place_complete")


def main():
    """Select a pipeline configuration and report one bounded attempt."""
    parser = argparse.ArgumentParser(description=__doc__)
    share = Path(get_package_share_directory("visual_grasping"))
    parser.add_argument("--config", type=Path, default=share / "config/tabletop.yaml")
    parser.add_argument("--scene", type=Path, default=TABLETOP_DIR / "scene.xml")
    parser.add_argument("--target-selector", choices=_TARGET_SELECTORS, help="Override the target selector.")
    parser.add_argument("--target-text", help="Short phrase identifying the object to grasp.")
    parser.add_argument("--fallback-text", help="Retry SAM 3 once with this phrase only after a text miss.")
    parser.add_argument("--placement-zone", type=int, help="Numbered destination in a multi-zone tray.")
    parser.add_argument("--placed-box", nargs=6, type=float, action="append", default=[],
                        help="Previous planned deposit center XYZ and estimated size XYZ in meters.")
    parser.add_argument("--target-pixel", type=int, nargs=2, metavar=("U", "V"), help="Positive target pixel.")
    parser.add_argument("--target-box", type=int, nargs=4, metavar=("LEFT", "TOP", "RIGHT", "BOTTOM"),
                        help="Target box in original image pixel coordinates.")
    parser.add_argument("--strategy", type=canonical_strategy, choices=STRATEGIES, help="Select the approach controller.")
    parser.add_argument("--tracker", choices=TRACKERS, help="Track a locked grasp during arm travel.")
    parser.add_argument("--mesh", help="CAD mesh key (default: target for single-object scenes).")
    parser.add_argument("--library", type=Path, help="Override the preset library YAML file.")
    parser.add_argument("--generator", choices=GRASP_GENERATORS)
    parser.add_argument("--output", type=Path, help="Directory for captured data and the result.")
    parser.add_argument("--record-closure", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--observation", type=Path, help="Replay a stored observation.npz.")
    parser.add_argument("--candidates", type=Path, help="Replay matching saved candidates.")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--plan-only", action="store_true", help="Plan an approach without moving the arm.")
    modes.add_argument("--infer-only", action="store_true", help="Record candidates without moving the robot.")
    args = parser.parse_args()
    if args.record_closure and args.output is None:
        parser.error("Recording closure requires --output.")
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
    if args.tracker:
        config["target_tracker"] = args.tracker
    if args.generator:
        config["grasp_generator"] = args.generator
    try:
        select_strategy(config, args.strategy)
    except ValueError as error:
        parser.error(str(error))
    if args.library and config["grasp_generator"] != "preset":
        parser.error("--library requires --generator preset.")
    query = TargetQuery(
        text=args.target_text,
        fallback_text=args.fallback_text,
        pixel_uv=tuple(args.target_pixel) if args.target_pixel is not None else None,
        box_xyxy=tuple(args.target_box) if args.target_box is not None else None,
    )
    scene = ET.parse(args.scene).getroot()
    for key, supported in {"target_selector": _TARGET_SELECTORS, "grasp_generator": GRASP_GENERATORS,
                           "planner": ("moveit",),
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
    except (RuntimeError, ValueError, LookupError, OSError, yaml.YAMLError, TransformException,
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
