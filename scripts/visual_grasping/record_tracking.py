#!/usr/bin/env python3
"""Record aligned RGB-D wrist sweeps in the Nova 5 two-object MuJoCo scene."""

import argparse
import json
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from scipy.spatial.transform import Rotation
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml

from evaluate import Evaluation, read_cases
from visual_grasping.configuration import TABLETOP_DIR, load_config
from visual_grasping.interfaces import TargetQuery
from visual_grasping.perception.rgbd import Camera
from visual_grasping.perception.target_selection import Sam3Selector
from visual_grasping.planning_execution.planner import JOINTS
from visual_grasping.planning_execution.ros_calls import wait
from visual_grasping.simulation import numbers


def sweep_trajectory(scene, settings):
    """Build a simulation-only joint excursion starting and ending at observe."""
    key = scene.find("keyframe/key[@name='observe']")
    home = numbers(key, "qpos", "")[:len(JOINTS)]
    offsets = np.asarray(settings["joint_offsets_rad"], dtype=float)
    seconds = float(settings["seconds_per_leg"])
    if (offsets.ndim != 2 or offsets.shape[1] != len(JOINTS) or len(offsets) < 2
            or not np.isfinite(offsets).all() or not np.allclose(offsets[-1], 0)
            or not np.isfinite(seconds) or seconds <= 0):
        raise ValueError("The joint sweep requires timed six-axis offsets ending at zero.")
    motion = JointTrajectory(joint_names=list(JOINTS))
    for index, delta in enumerate(offsets, start=1):
        motion.points.append(JointTrajectoryPoint(
            positions=(home + delta).tolist(), velocities=[0.0] * len(JOINTS),
            time_from_start=Duration(seconds=seconds * index).to_msg(),
        ))
    return motion


class WristEvaluation(Evaluation):
    """Use the existing simulator reset and independently record pose references."""

    def __init__(self, node, scene):
        """Set up simulator-only measurements, camera and asynchronous arm motion."""
        super().__init__(node, scene)
        self.references = []
        self.camera = Camera(node)
        self.arm = ActionClient(node, FollowJointTrajectory,
                                "/nova5_group_controller/follow_joint_trajectory")

    def _receive(self, message):
        """Retain time-stamped free-body poses exclusively for post-run scoring."""
        super()._receive(message)
        bodies = {body.name: body.pose.pose for body in message.free_joints}
        if bodies.keys() == self.samples.keys():
            stamp = message.header.stamp
            self.references.append((stamp.sec * 10**9 + stamp.nanosec, bodies))

    def sweep(self, motion, frame):
        """Capture fresh frames while moving the simulated arm, cancelling on failure."""
        if not self.arm.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("The simulated Nova 5 trajectory controller is unavailable.")
        goal = FollowJointTrajectory.Goal(trajectory=motion)
        start = self.node.get_clock().now().nanoseconds
        handle = wait(self.node, self.arm.send_goal_async(goal), 5.0)
        if not handle.accepted:
            raise RuntimeError("The simulated wrist sweep was rejected.")
        result = handle.get_result_async()
        samples = []
        stamp = start
        deadline = time.monotonic() + 60
        try:
            while not result.done():
                if time.monotonic() > deadline:
                    raise RuntimeError("The simulated wrist sweep timed out.")
                obs = self.camera.capture(frame, stamp)
                stamp = obs.stamp_ns
                samples.append(obs)
        finally:
            if not result.done():
                wait(self.node, handle.cancel_goal_async(), 3.0)
        response = result.result()
        if (response.status != GoalStatus.STATUS_SUCCEEDED
                or response.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
            raise RuntimeError(f"The simulated wrist sweep failed: {response.result.error_string}")
        return samples

    def run(self, cases, pipeline, motion, output):
        """Record identical inputs for both trackers, keeping scoring data separate."""
        poses = cases[0]["poses"]
        queries = {case["expected"]: TargetQuery(**case["query"]) for case in cases}
        if (queries.keys() != self.start_z.keys() or len(queries) != len(cases)
                or any(case["poses"] != poses for case in cases)):
            raise ValueError("Each layout needs one prompt per body at identical initial poses.")
        self.prepare(poses)
        frame = pipeline["planning_frame"]
        seed = self.camera.capture(frame, self.node.get_clock().now().nanoseconds)
        selector = Sam3Selector(pipeline)
        masks = {name: selector.select(seed, query).image_mask for name, query in queries.items()}
        # Discard frames queued during the two independent prompt calls.
        fresh = self.camera.capture(frame, self.node.get_clock().now().nanoseconds)
        self.camera.capture(frame, fresh.stamp_ns)
        self.references.clear()
        frames = [seed, *self.sweep(motion, frame)]
        if any(not np.array_equal(f.intrinsics, seed.intrinsics) for f in frames):
            raise RuntimeError("The camera calibration changed during the sweep.")
        save_reference(output, self.references, frames[1:])
        np.savez_compressed(output / "masks.npz", **masks)
        np.savez_compressed(
            output / "rgbd.npz", stamp_ns=[f.stamp_ns for f in frames],
            rgb=[f.rgb for f in frames], depth_m=[f.depth_m for f in frames],
            planning_from_camera=[f.planning_from_camera for f in frames],
            intrinsics=seed.intrinsics, frame=seed.frame, planning_frame=seed.planning_frame,
        )
        print(f"Saved one seed and {len(frames) - 1} sweep frames.", flush=True)


def save_reference(output, references, frames):
    """Store nearest simulator poses for evaluation, excluding the initialization image."""
    if not references or len(frames) < 2:
        raise RuntimeError("Missing simulator references or camera frames.")
    times = np.array([t for t, _ in references])
    indices = [np.argmin(np.abs(times - frame.stamp_ns)) for frame in frames]
    stamps = np.array([frame.stamp_ns for frame in frames])
    if np.max(np.abs(times[indices] - stamps)) > 60_000_000:
        raise RuntimeError("No nearby free-body measurement for a wrist image.")
    poses = {}
    for name in references[0][1]:
        matrices = []
        for i in indices:
            body = references[i][1][name]
            p, q = body.position, body.orientation
            matrix = np.eye(4)
            matrix[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            matrix[:3, 3] = [p.x, p.y, p.z]
            matrices.append(matrix)
        poses[name] = matrices
    np.savez(output / "reference.npz", stamp_ns=stamps, reference_ns=times[indices], **poses)


def main():
    """Repeat configured layouts and wrist sweeps in an isolated MuJoCo domain."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path,
                        default=Path("src/visual_grasping/config/wrist_tracking.yaml"))
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--variant", default="stock", choices=("stock", "ycb"))
    parser.add_argument("--sweep", choices=("normal", "edge", "both"), default="both")
    parser.add_argument("--sam3-port", type=int, help="Override the SAM 3 service port.")
    parser.add_argument("--output", type=Path, required=True, help="New recording directory.")
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error("Specify at least one repeat.")
    settings = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    pipeline = load_config(args.config.parent / settings["pipeline_config"])
    if args.sam3_port is not None:
        pipeline["sam3_port"] = args.sam3_port
    variant = settings["scenes"][args.variant]
    scene = ET.parse(TABLETOP_DIR / variant["xml"]).getroot()
    names = {b.get("name") for b in scene.findall("worldbody/body") if b.find("freejoint") is not None}
    cases = read_cases(args.config.parent / variant["cases"], names, scene)
    args.output.mkdir(parents=True, exist_ok=False)
    metadata = {"variant": args.variant, "settings": settings, "cases": cases, "repeats": args.repeats}
    (args.output / "configuration.json").write_text(json.dumps(metadata, indent=2) + "\n")
    rclpy.init()
    node = rclpy.create_node("wrist_recording", parameter_overrides=[Parameter("use_sim_time", value=True)])
    try:
        evaluation = WristEvaluation(node, scene)
        # Wait for the clock, camera and TF before the first controller switch.
        evaluation.camera.capture(pipeline["planning_frame"], 0)
        for mode in (("normal", "edge") if args.sweep == "both" else [args.sweep]):
            motion = sweep_trajectory(scene, settings[mode])
            for layout, indices in enumerate(settings["layouts"], start=1):
                if any(not 1 <= i <= len(cases) for i in indices):
                    raise ValueError("Layout numbers must refer to valid one-based cases.")
                for repeat in range(1, args.repeats + 1):
                    output = args.output / mode / f"layout_{layout}_run_{repeat}"
                    output.mkdir(parents=True)
                    print(f"Recording {output} ...", flush=True)
                    evaluation.run([cases[i - 1] for i in indices], pipeline, motion, output)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
