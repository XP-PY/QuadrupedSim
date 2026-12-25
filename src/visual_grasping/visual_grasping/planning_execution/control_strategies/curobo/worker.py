"""Run NVIDIA cuRobo in its own interpreter, with no ROS dependencies."""

import json
from pathlib import Path
import socket
import sys
from tempfile import TemporaryDirectory
import time
import traceback

import numpy as np
from scipy.spatial.transform import Rotation
import torch
from curobo.inverse_kinematics import InverseKinematics, InverseKinematicsCfg
from curobo.trajectory_optimizer import TrajectoryOptimizer, TrajectoryOptimizerCfg
from curobo.types import GoalToolPose, JointState, Pose

from model import robot_config


def tensor(data):
    """Make a single-batch FP32 CUDA tensor."""
    return torch.as_tensor(data, device="cuda", dtype=torch.float32).unsqueeze(0)


def pose(matrix):
    """Convert a planning-frame matrix to cuRobo's scalar-first quaternion."""
    transform = np.asarray(matrix)
    quat = Rotation.from_matrix(transform[:3, :3]).as_quat()
    return Pose(position=tensor(transform[:3, 3]), quaternion=tensor(quat[[3, 0, 1, 2]]))


class Optimizer:
    """Keep both GPU solvers and their collision caches alive for one approach."""

    def __init__(self, request, folder, cache):
        """Load the actual arm and fixed scene. Only the target pose may change."""
        robot = robot_config(request, folder, cache)
        settings = dict(robot=robot, scene_model={"cuboid": request["boxes"]},
                        optimizer_collision_activation_distance=.005)
        self.opt = TrajectoryOptimizer(TrajectoryOptimizerCfg.create(
            # Preserve a feasible initial velocity when very little path remains.
            **settings, num_seeds=1, enable_timeopt=False, minimum_trajectory_dt=.04,
            position_tolerance=.0015, orientation_tolerance=.03,
        ))
        self.ik = InverseKinematics(InverseKinematicsCfg.create(
            **settings, num_seeds=8, position_tolerance=.0007, orientation_tolerance=.005,
        ))
        self.names = request["names"]
        if self.opt.joint_names != self.names or self.ik.joint_names != self.names:
            raise ValueError("cuRobo and MoveIt joint orders disagree.")
        self.spheres = sum(map(len, robot["robot_cfg"]["kinematics"]["collision_spheres"].values()))

    def flange(self, joints):
        """Return the cuRobo forward transform for independent MoveIt verification."""
        state = JointState.from_position(tensor(joints), joint_names=self.names)
        tool = self.opt.compute_kinematics(state).tool_poses
        result = np.eye(4)
        result[:3, 3] = tool.position.flatten().cpu().numpy()
        result[:3, :3] = Rotation.from_quat(tool.quaternion.flatten().cpu().numpy()[[1, 2, 3, 0]]).as_matrix()
        return result.tolist()

    def solve(self, request):
        """Fit a remaining trajectory to a measured start and a fresh flange goal.

        The terminal IK branch is seeded from the end of the original path.
        A successful pose solve alone does not authorize motion.
        """
        for solver in (self.ik, self.opt):
            solver.scene_collision_checker.update_obstacle_pose("target", pose(request["target"]))
        start = JointState.from_position(tensor(request["q"]), joint_names=self.names)
        start.velocity = tensor(request["v"])
        goal = GoalToolPose.from_poses({"Link6": pose(request["goal"]).unsqueeze(1)},
                                       ordered_tool_frames=["Link6"])
        seed = tensor(request["seed"]).unsqueeze(1)
        if seed.shape != (1, 1, self.opt.action_horizon, 6):
            raise ValueError("Expected one joint path at the solver control horizon.")
        previous = JointState.from_position(seed[:, 0, -1].contiguous(), joint_names=self.names)
        result = self.ik.solve_pose(goal, previous, seed_config=seed[:, :, -1].contiguous())
        if not result.success.item():
            return {"failure": "ik"}
        # Lock the independently solved end configuration. A pose-only soft
        # objective can leave several millimeters of approach error.
        seed[:, :, -1] = result.js_solution.position
        solution = self.opt.solve_pose(goal, start, seed_traj=seed, use_implicit_goal=True,
                                       finetune_attempts=0)
        if not solution.success.item():
            return {"failure": "trajectory"}
        path = solution.js_solution
        return {"q": path.position[0, 0].cpu().tolist(), "dt": path.dt.item()}


def serve(channel, cache):
    """Process one isolated stream of newline-delimited JSON requests."""
    with TemporaryDirectory() as tmp, channel.makefile("rb") as reader:
        optimizer = None
        for line in reader:
            try:
                request = json.loads(line)
                begin = time.monotonic()
                if optimizer is None:
                    optimizer = Optimizer(request, Path(tmp), cache)
                    reply = dict(horizon=optimizer.opt.action_horizon, spheres=optimizer.spheres,
                                 fk=optimizer.flange(request["q"]))
                else:
                    reply = optimizer.solve(request)
                reply["ms"] = round((time.monotonic() - begin) * 1000, 3)
                channel.sendall(json.dumps(reply, allow_nan=False).encode() + b"\n")
            except Exception as exc:
                traceback.print_exc()
                channel.sendall(json.dumps({"error": str(exc)}).encode() + b"\n")
                return


if __name__ == "__main__":
    with socket.socket(fileno=int(sys.argv[1])) as stream:
        serve(stream, Path(sys.argv[2]))
