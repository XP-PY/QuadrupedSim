#!/usr/bin/env python3
"""Run a fixed 3D query through the ROS planning interface and save the published route."""

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import signal
import subprocess
import time

from nav_msgs.msg import Path as PathMessage
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
import yaml

from d1_max_slam.global_planning import checked_pose, planning_config
from d1_max_slam.global_planning_ros import pose_values


def measure(config, message, folder):
    """Save ordered base poses and geometric diagnostics without evaluating traversability."""
    if message.header.frame_id != config.map_frame or any(
            pose.header.frame_id != config.map_frame for pose in message.poses):
        raise ValueError("Unexpected global planning path frame.")
    poses = np.array([checked_pose(pose_values(pose)) for pose in message.poses])
    xyz = poses[:, :3]
    np.savetxt(folder / "path.csv", poses, delimiter=",", header="x,y,z,qx,qy,qz,qw", comments="")
    return {
        "poses": len(poses),
        "length_m": float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum()),
        "min_z_m": float(xyz[:, 2].min()),
        "max_z_m": float(xyz[:, 2].max()),
        "height_change_m": float(xyz[-1, 2] - xyz[0, 2]),
        "start_error_m": float(np.linalg.norm(xyz[0] - config.start[:3])),
        "goal_error_m": float(np.linalg.norm(xyz[-1] - config.goal[:3])),
        "goal_z_error_m": float(xyz[-1, 2] - config.goal[2]),
    }


def query(node, command, folder, timeout):
    """Capture one retained path and terminal status in an isolated ROS domain."""
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    statuses, paths = [], []
    node.create_subscription(String, "/global_planning/status", statuses.append, qos)
    node.create_subscription(PathMessage, "/global_planning/path", paths.append, qos)
    end = time.monotonic() + timeout
    with (folder / "launch.log").open("w", encoding="utf-8") as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
                if process.poll() is not None:
                    raise RuntimeError(f"Global planner exited early. See {log.name}.")
                if statuses and paths:
                    state = statuses[-1].data
                    if state in ("failed", "no_path", "succeeded") and bool(paths[-1].poses) == (state == "succeeded"):
                        return state, paths[-1]
            raise TimeoutError(f"No complete planning result. See {log.name}.")
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=20)


def main():
    """Launch a manual experiment once and save its exact inputs and route metrics."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("experiment", type=Path)
    parser.add_argument("--map-path", required=True, type=Path)
    parser.add_argument("--algorithm-config", type=Path)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--timeout", type=float, default=90.0)
    args = parser.parse_args()
    profile = yaml.safe_load(args.experiment.read_text(encoding="utf-8"))
    config = planning_config(profile, args.experiment, str(args.map_path))
    if config.start is None or config.goal is None or config.use_sim_time:
        parser.error("Use manual start and goal poses with use_sim_time: false.")
    folder = args.output_dir.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    params = args.algorithm_config or (Path(__file__).resolve().parents[2] /
                                        "src/d1_max_slam/config/algorithms" / f"{profile['algorithm']}.yaml")
    shutil.copyfile(params, folder / "algorithm.yaml")
    shutil.copyfile(args.experiment, folder / "experiment.yaml")
    command = [
        "ros2", "launch", "d1_max_slam", "experiment.launch.py",
        f"experiment_config:={folder / 'experiment.yaml'}", f"map_path:={config.map_path}",
        f"algorithm_config:={folder / 'algorithm.yaml'}",
    ]
    digest = hashlib.sha256()
    with config.map_path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    rclpy.init()
    node = rclpy.create_node("global_planning_benchmark")
    try:
        status, path = query(node, command, folder, args.timeout)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    metrics = {"algorithm": profile["algorithm"], "map_sha256": digest.hexdigest(),
               "frame": config.map_frame, "status": status}
    if status == "succeeded":
        metrics.update(measure(config, path, folder))
    summary = json.dumps(metrics, indent=2, allow_nan=False)
    (folder / "metrics.json").write_text(summary + "\n", encoding="utf-8")
    print(summary)
    if status != "succeeded":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
