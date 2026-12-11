#!/usr/bin/env python3
"""Run scene resets and score visual grasping with simulator-only object poses."""

import argparse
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
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import SwitchController
from mujoco_ros2_control_msgs.msg import FreeJointState, FreeJointStateArray, SimulationState
from mujoco_ros2_control_msgs.srv import ResetWorld

from visual_grasping.planning_execution.ros_calls import service
from visual_grasping.simulation import numbers


CASES = ((0.42, 0.0, 0.0), (0.40, 0.035, 25.0), (0.455, -0.035, 60.0))


class Evaluation:
    """Observe simulator poses independently of the task node."""

    def __init__(self, node, scene):
        """Subscribe to target ground truth and read the evaluation geometry."""
        self.node = node
        self.samples = []
        self.subscription = node.create_subscription(
            FreeJointStateArray, "/visual_grasping/evaluation/free_joint_states", self._receive, 10
        )
        self.reset = node.create_client(ResetWorld, "/mujoco_ros2_control_node/reset_world")
        self.switch = node.create_client(SwitchController, "/controller_manager/switch_controller")
        self.start_z = numbers(scene.find("worldbody/body[@name='target']"), "pos", "")[2]
        self.placement = numbers(scene.find("worldbody/geom[@name='placement_marker']"), "pos", "")[:2]

    def controllers(self, active):
        """Switch the motion controllers so their previous command cannot survive a reset."""
        names = ["nova5_group_controller", "gripper_controller"]
        result = service(self.node, self.switch, SwitchController.Request(
            activate_controllers=names if active else [],
            deactivate_controllers=[] if active else names,
            strictness=SwitchController.Request.STRICT, timeout=Duration(sec=3),
        ))
        if not result.ok:
            raise RuntimeError("The simulator could not switch the motion controllers for reset.")

    def _receive(self, message):
        """Record the measured world pose of the target only."""
        for body in message.free_joints:
            if body.name == "target":
                p = body.pose.pose.position
                stamp = message.header.stamp
                self.samples.append((stamp.sec + stamp.nanosec * 1e-9, p.x, p.y, p.z))

    def prepare(self, xy_yaw):
        """Reset the robot to observe and place the object at a test pose."""
        x, y, angle = xy_yaw
        body = FreeJointState(name="target")
        body.pose.pose.position.x = x
        body.pose.pose.position.y = y
        body.pose.pose.position.z = float(self.start_z)
        body.pose.pose.orientation.w = math.cos(math.radians(angle) / 2)
        body.pose.pose.orientation.z = math.sin(math.radians(angle) / 2)
        self.controllers(False)
        try:
            response = service(self.node, self.reset, ResetWorld.Request(
                keyframe="observe", state_overrides=SimulationState(free_joints=[body])
            ))
        finally:
            self.controllers(True)
        if not response.success:
            raise RuntimeError(f"Scene reset failed: {response.message}.")
        self.samples.clear()
        deadline = time.monotonic() + 6.0
        while len(self.samples) < 12 and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if len(self.samples) < 12 or np.linalg.norm(np.asarray(self.samples[-1][1:3]) - (x, y)) > 0.008:
            raise RuntimeError("Ground truth did not confirm the requested test pose.")
        self.samples[:] = self.samples[-1:]

    def attempt(self, scene_path, generator, directory):
        """Run a single task process and independently score lift and placement."""
        directory.mkdir(parents=True, exist_ok=False)
        command = ["ros2", "run", "visual_grasping", "pick_place", "--scene", str(scene_path),
                   "--generator", generator, "--output", str(directory)]
        with (directory / "task.log").open("w", encoding="utf-8") as transcript:
            process = subprocess.Popen(command, stdout=transcript, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            try:
                deadline = time.monotonic() + 160.0
                while process.poll() is None and time.monotonic() < deadline:
                    rclpy.spin_once(self.node, timeout_sec=0.1)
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
        settle = time.monotonic() + 0.8
        while time.monotonic() < settle:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        samples = np.asarray(self.samples)
        np.savetxt(directory / "target_path.csv", samples, delimiter=",", comments="",
                   header="simulation_time_s,x_m,y_m,z_m")
        lift = float(samples[:, 3].max() - samples[0, 3])
        placement_error = float(np.linalg.norm(samples[-1, 1:3] - self.placement))
        final_height_error = float(abs(samples[-1, 3] - samples[0, 3]))
        result_file = directory / "result.json"
        process_report = (json.loads(result_file.read_text(encoding="utf-8"))
                          if result_file.is_file() else {})
        return {
            "task": process_report,
            "lift_m": lift,
            "placement_error_m": placement_error,
            "final_height_error_m": final_height_error,
            "success": process.returncode == 0 and 0.07 <= lift <= 0.30 and placement_error <= 0.04
            and final_height_error <= 0.020,
        }


def main():
    """Evaluate reproducible placements and save observations, candidates, and metrics."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=Path("sim/scenes/nova5_tabletop/scene.xml"))
    parser.add_argument("--generator", default="graspgenx", choices=("graspgenx", "top_down"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--case", type=int, choices=range(1, len(CASES) + 1),
                        help="Run just this numbered placement.")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node("visual_grasp_evaluation")
    rows = []
    try:
        evaluation = Evaluation(node, ET.parse(args.scene).getroot())
        for index, pose in enumerate(CASES, start=1):
            if args.case and index != args.case:
                continue
            evaluation.prepare(pose)
            result = evaluation.attempt(args.scene, args.generator, args.output / f"case_{index}")
            row = {"case": index, "start_xy_m_yaw_deg": pose, **result}
            rows.append(row)
            print(json.dumps(row), flush=True)
    finally:
        result = {"successes": sum(row["success"] for row in rows), "trials": len(rows), "cases": rows}
        (args.output / "evaluation.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if all(row["success"] for row in rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
