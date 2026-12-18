#!/usr/bin/env python3
"""Run scene resets and score visual grasping with simulator-only object poses."""

import argparse
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
import yaml
from visual_grasping.evaluation.protocol import placement_xy
from visual_grasping.evaluation.scoring import score_paths
from geometry_msgs.msg import TwistStamped
from mujoco_ros2_control_msgs.msg import FreeJointState, FreeJointStateArray
from mujoco_ros2_control_msgs.srv import SetFreeJointState
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener

from visual_grasping.configuration import STRATEGIES, TABLETOP_DIR, TRACKERS, camera_prompt
from visual_grasping.perception.grasp_generation import GRASP_GENERATORS
from visual_grasping.planning_execution.planner import JOINTS
from visual_grasping.planning_execution.ros_calls import service
from visual_grasping.simulation import WorldReset, numbers


CASES = ((0.42, 0.0, 0.0), (0.40, 0.035, 25.0), (0.455, -0.035, 60.0))


def read_cases(path, names, scene=None):
    """Validate the test layouts before moving any simulated bodies."""
    if path is None:
        if names != {"target"}:
            raise ValueError("Use --cases to specify prompts and poses for this scene.")
        return [{"expected": "target", "poses": {"target": pose}} for pose in CASES]
    cases = yaml.safe_load(path.read_text(encoding="utf-8"))["cases"]
    if not isinstance(cases, list) or not cases:
        raise ValueError("The evaluation file requires a nonempty list of cases.")
    for index, case in enumerate(cases, start=1):
        poses = case["poses"]
        if not isinstance(poses, dict) or set(poses) != names or case["expected"] not in names:
            raise ValueError(f"Case {index} must identify the scene bodies {sorted(names)}.")
        for pose in poses.values():
            if np.shape(pose) != (3,) or not np.isfinite(pose).all():
                raise ValueError(f"Case {index} requires finite [x, y, yaw] poses.")
        if "gemini305" in case and isinstance(case["query"], dict):
            case["query"] = camera_prompt({**case["query"], "gemini305": case["gemini305"]}, scene)
        query = case["query"]
        if not isinstance(query, dict) or not query or set(query) - {"text", "pixel_uv", "box_xyxy"}:
            raise ValueError(f"Case {index} requires a text, pixel_uv, or box_xyxy query.")
        if "text" in query and (not isinstance(query["text"], str) or not query["text"].strip()):
            raise ValueError(f"Case {index} requires nonempty prompt text.")
        for field, count in (("pixel_uv", 2), ("box_xyxy", 4)):
            if field in query:
                values = query[field]
                if (not isinstance(values, list) or len(values) != count
                        or not all(type(v) is int and v >= 0 for v in values)):
                    raise ValueError(f"Case {index} requires {count} pixel coordinates for {field}.")
    return cases


def prompt_arguments(query):
    """Forward only user-visible prompts to the task, never the expected body or pose."""
    if not query:
        return []
    args = ["--target-selector", "sam3"]
    if "text" in query:
        args.extend(["--target-text", query["text"]])
    if "fallback_text" in query:
        args.extend(["--fallback-text", query["fallback_text"]])
    for field, option in (("pixel_uv", "--target-pixel"), ("box_xyxy", "--target-box")):
        if field in query:
            args.extend([option, *map(str, query[field])])
    return args


class Evaluation:
    """Observe simulator poses independently of the task node."""

    def __init__(self, node, scene):
        """Subscribe to all free-body poses and read the evaluation geometry."""
        self.node = node
        self.start_z = {
            body.get("name"): float(numbers(body, "pos", "")[2])
            for body in scene.findall("worldbody/body") if body.find("freejoint") is not None
        }
        if not self.start_z or any(not name or Path(name).name != name for name in self.start_z):
            raise ValueError("The scene requires named free bodies without path components.")
        self.samples = {name: [] for name in self.start_z}
        self.poses = {}
        self.orientation_samples = {name: [] for name in self.start_z}
        self.arm_samples = []
        self.subscription = node.create_subscription(
            FreeJointStateArray, "/visual_grasping/evaluation/free_joint_states", self._receive, 10
        )
        self.observe = numbers(scene.find("keyframe/key[@name='observe']"), "qpos", "")[:len(JOINTS)]
        self.departed = False
        self.servo_started = None
        self.servo = node.create_subscription(TwistStamped, "/servo_node/delta_twist_cmds",
                                              self._servo, 10)
        self.joints = node.create_subscription(JointState, "/joint_states", self._motion,
                                                qos_profile_sensor_data)
        self.shift_service = node.create_client(
            SetFreeJointState, "/mujoco_ros2_control_node/set_free_joint_state"
        )
        self.world = WorldReset(node)
        self.scene = scene
        if scene.find("worldbody/body[@name='robosuite_arena']") is not None:
            self.buffer = Buffer(node=node)
            self.listener = TransformListener(self.buffer, node)

    def measured_tcp(self):
        """Get the gripper position at rest in the Nova 5 base frame for release scoring."""
        try:
            tf = self.buffer.lookup_transform("dummy_link", "gripper_tcp", rclpy.time.Time())
        except TransformException as error:
            raise RuntimeError(f"Missing TCP transform for scoring: {error}") from error
        stamp = tf.header.stamp
        now = next(iter(self.samples.values()))[-1][0]
        if abs(now - (stamp.sec + stamp.nanosec * 1e-9)) > 0.25:
            raise RuntimeError("The TCP transform is stale relative to the final object sample.")
        p = tf.transform.translation
        return [p.x, p.y, p.z]

    def _motion(self, message):
        """Detect actual departure from the observation pose, ignoring finger motion."""
        angles = dict(zip(message.name, message.position))
        if all(joint in angles for joint in JOINTS):
            self.departed = max(abs(angles[j] - q) for j, q in zip(JOINTS, self.observe)) > 0.025
            stamp = message.header.stamp
            self.arm_samples.append((stamp.sec + stamp.nanosec * 1e-9,
                                     *(angles[j] for j in JOINTS), angles.get("left_finger_joint", np.nan)))

    def _servo(self, message):
        """Mark the first nonzero velocity, independently of the simulated arm state."""
        if self.servo_started is None and any(
            abs(x) > 0.001 for x in (message.twist.linear.x, message.twist.linear.y, message.twist.linear.z)
        ):
            stamp = message.header.stamp
            self.servo_started = stamp.sec + stamp.nanosec * 1e-9

    def shift_target(self, case, shift):
        """Displace the selected free body once without resetting the controllers."""
        name = case["expected"]
        # Preserve settled height and orientation, including small contact deflections.
        moved = FreeJointState(name=name, pose=deepcopy(self.poses[name]))
        moved.pose.pose.position.x += shift[0]
        moved.pose.pose.position.y += shift[1]
        stamp = self.samples[name][-1][0]
        response = service(self.node, self.shift_service, SetFreeJointState.Request(free_joints=[moved]))
        if not response.success:
            raise RuntimeError(f"Target displacement failed: {response.message}")
        return {"xy_m": shift, "requested_at_s": stamp}

    def body_state(self, name, x, y, yaw, z=None):
        """Use tabletop height unless a parked object's absolute Z is supplied in meters."""
        body = FreeJointState(name=name)
        body.pose.pose.position.x = float(x)
        body.pose.pose.position.y = float(y)
        body.pose.pose.position.z = self.start_z[name] if z is None else float(z)
        body.pose.pose.orientation.w = math.cos(math.radians(yaw) / 2)
        body.pose.pose.orientation.z = math.sin(math.radians(yaw) / 2)
        return body

    def _receive(self, message):
        """Keep complete, synchronized simulator samples for every free body."""
        poses = {body.name: body.pose for body in message.free_joints}
        if poses.keys() != self.samples.keys():
            return
        self.poses = poses
        stamp = message.header.stamp
        for name, pose in poses.items():
            p = pose.pose.position
            self.samples[name].append((stamp.sec + stamp.nanosec * 1e-9, p.x, p.y, p.z))
            q = pose.pose.orientation
            self.orientation_samples[name].append((q.w, q.x, q.y, q.z))

    def prepare(self, poses):
        """Reset the arm and all movable objects, then confirm their positions."""
        bodies = [self.body_state(name, *pose) for name, pose in poses.items()]
        self.world.observe(bodies)
        for samples in self.samples.values():
            samples.clear()
        for samples in self.orientation_samples.values():
            samples.clear()
        self.arm_samples.clear()
        deadline = time.monotonic() + 6.0
        while min(map(len, self.samples.values())) < 12 and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        for name, samples in self.samples.items():
            start = (*poses[name][:2], poses[name][3] if len(poses[name]) == 4 else self.start_z[name])
            if len(samples) < 12 or np.linalg.norm(np.asarray(samples[-1][1:]) - start) > 0.008:
                raise RuntimeError(f"Ground truth did not confirm the test pose for {name}.")
            samples[:] = samples[-1:]

    def attempt(self, scene_path, generator, directory, case, *, tracker, mesh, shift, library, config=None,
                strategy=None, shift_on_servo=False, placed_boxes=()):
        """Run a single task process and independently score lift and placement."""
        self.departed = False
        self.servo_started = None
        # Continuous sorting keeps the world but starts a new trajectory window.
        for samples in self.samples.values():
            samples[:] = samples[-1:]
        for samples in self.orientation_samples.values():
            samples[:] = samples[-1:]
        self.arm_samples[:] = self.arm_samples[-1:]
        displacement = None
        zone = case.get("zone")
        placement = placement_xy(self.scene, zone)
        directory.mkdir(parents=True, exist_ok=False)
        command = ["ros2", "run", "visual_grasping", "pick_place", "--scene", str(scene_path),
                   "--generator", generator, "--output", str(directory),
                   *prompt_arguments(case.get("query"))]
        if zone is not None:
            command.extend(["--placement-zone", str(zone)])
        for box in placed_boxes:
            command.extend(["--placed-box", *map(str, box)])
        if config:
            command.extend(["--config", str(config)])
        if strategy:
            command.extend(["--strategy", strategy])
        if tracker:
            command.extend(["--tracker", tracker])
        if mesh:
            command.extend(["--mesh", mesh])
        if library:
            command.extend(["--library", str(library)])
        with (directory / "task.log").open("w", encoding="utf-8") as transcript:
            process = subprocess.Popen(command, stdout=transcript, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            try:
                deadline = time.monotonic() + 160.0
                while process.poll() is None and time.monotonic() < deadline:
                    rclpy.spin_once(self.node, timeout_sec=0.1)
                    if shift is not None and displacement is None and self.departed:
                        if shift_on_servo:
                            now = self.samples[case["expected"]][-1][0]
                            if self.servo_started is None or now < self.servo_started + 0.12:
                                continue
                        displacement = self.shift_target(case, shift)
                        if shift_on_servo:
                            displacement["servo_started_at_s"] = self.servo_started
                if process.poll() is None:
                    raise RuntimeError("The pick-and-place process exceeded 160 seconds.")
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        process.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGTERM)
                        process.wait(timeout=8)
        last_stamp = self.samples[case["expected"]][-1][0]
        settle = time.monotonic() + 0.8
        while time.monotonic() < settle:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if self.samples[case["expected"]][-1][0] <= last_stamp:
            raise RuntimeError("No fresh simulator poses after the task ended.")
        paths = {name: np.asarray(self.samples[name]) for name in case.get("active_objects", self.samples)}
        # Keep simulator truth separate from the task's observations and input arguments.
        np.savez_compressed(directory / "reference.npz", arm=np.asarray(self.arm_samples),
                            joints=[*JOINTS, "left_finger_joint"],
                            **{name: np.column_stack((samples, self.orientation_samples[name]))
                               for name, samples in self.samples.items()})
        for name, samples in paths.items():
            np.savetxt(directory / f"{name}_path.csv", samples, delimiter=",", comments="",
                       header="simulation_time_s,x_m,y_m,z_m")
        result_file = directory / "result.json"
        process_report = (json.loads(result_file.read_text(encoding="utf-8"))
                          if result_file.is_file() else {})
        if displacement is not None:
            path = paths[case["expected"]]
            after = path[path[:, 0] >= displacement["requested_at_s"]]
            observed = after[:, 1:3] - path[0, 1:3]
            matches = np.flatnonzero(np.linalg.norm(observed - shift, axis=1) < 0.002)
            displacement["confirmed_at_s"] = float(after[matches[0], 0]) if matches.size else None
        shifted = displacement is not None and displacement["confirmed_at_s"] is not None
        completed = process.returncode == 0 and (shift is None or shifted)
        return {
            "task": process_report,
            "shift": displacement,
            "placement_xy_m": placement.tolist(),
            **score_paths(paths, case["expected"], placement, completed),
        }


def main():
    """Evaluate reproducible placements and save observations, candidates, and metrics."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=TABLETOP_DIR / "scene.xml")
    parser.add_argument("--shift-xy-m", nargs=2, type=float, metavar=("DX", "DY"),
                        help="Shift the target once after arm motion starts, in simulation meters.")
    parser.add_argument("--shift-on-servo", action="store_true",
                        help="Delay displacement until 120 ms after the first Servo translation command.")
    parser.add_argument("--strategy", choices=STRATEGIES, help="Approach controller override.")
    parser.add_argument("--tracker", choices=TRACKERS, help="Override the pipeline pose tracker.")
    parser.add_argument("--mesh", help="Known mesh key, supplied independently of evaluation truth.")
    parser.add_argument("--library", type=Path, help="Override the reviewed preset YAML file.")
    parser.add_argument("--config", type=Path, help="Pipeline YAML forwarded to pick_place.")
    parser.add_argument("--generator", default="graspgenx", choices=GRASP_GENERATORS)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--cases", type=Path, help="YAML file with named object poses and SAM 3 prompts.")
    parser.add_argument("--case", type=int, help="Run just this numbered placement.")
    args = parser.parse_args()
    if args.shift_on_servo and (args.strategy != "visual_servoing" or args.shift_xy_m is None):
        parser.error("--shift-on-servo requires --strategy visual_servoing and --shift-xy-m.")
    if args.library and args.generator != "preset":
        parser.error("--library requires --generator preset.")
    if args.shift_xy_m is not None and not np.isfinite(args.shift_xy_m).all():
        parser.error("The target displacement must be finite.")
    rclpy.init()
    node = rclpy.create_node("visual_grasp_evaluation")
    rows = []
    try:
        scene = ET.parse(args.scene).getroot()
        evaluation = Evaluation(node, scene)
        try:
            cases = read_cases(args.cases, set(evaluation.start_z), scene)
        except (KeyError, TypeError, ValueError, OSError, yaml.YAMLError) as error:
            parser.error(f"Invalid evaluation cases: {error}")
        if args.case is not None and not 1 <= args.case <= len(cases):
            parser.error(f"--case must be between 1 and {len(cases)}.")
        args.output.mkdir(parents=True, exist_ok=False)
        for index, case in enumerate(cases, start=1):
            if args.case is not None and index != args.case:
                continue
            evaluation.prepare(case["poses"])
            result = evaluation.attempt(args.scene, args.generator, args.output / f"case_{index}", case,
                                        tracker=args.tracker, mesh=args.mesh, shift=args.shift_xy_m,
                                        library=args.library, config=args.config,
                                        strategy=args.strategy, shift_on_servo=args.shift_on_servo)
            row = {"case": index, **case, "start_xy_m_yaw_deg": case["poses"][case["expected"]], **result}
            rows.append(row)
            summary = {
                "successes": sum(r["success"] for r in rows),
                "trials": len(rows),
                "wrong_picks": sum(bool(r["wrong_picks"]) for r in rows),
                "disturbances": sum(bool(r["disturbed_objects"]) for r in rows),
                "cases": rows,
            }
            (args.output / "evaluation.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
            print(json.dumps(row), flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if all(row["success"] for row in rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
