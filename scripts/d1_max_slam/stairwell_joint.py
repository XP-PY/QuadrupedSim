#!/usr/bin/env python3
"""Run the live FAST_LIO_LOCALIZATION2 and PCT benchmark with optional SCAN planning."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
import hashlib
import json
import multiprocessing
import os
from pathlib import Path
import pickle
import shutil
import signal
import subprocess
import sys

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as PathMessage
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
import yaml

from d1_max_slam.algorithms.pct_planner.node import PlannerNode
from d1_max_slam.global_planning_ros import pose_values
from stairwell_planning import A, B, C, CONFIG, collision_scene

# Trigger by simulation clock only. Neither the ground truth nor the estimated
# position is used to move the query times to easier points on the trajectory.
SCHEDULE = {
    "before_loss": (5, B),
    "floor12": (18, B), "floor13": (21, C),
    "up12a": (29.5, B), "turn12": (35.8, B), "up12b": (42.4, B),
    "floor21": (51.5, A), "floor23": (75.2, C),
    "up23a": (84.5, C), "turn23": (90.6, C), "up23b": (97.5, C),
    "floor32": (106.3, B), "floor31": (149.8, A),
    "down32a": (159.5, B), "turn32": (165.2, B), "down32b": (171.7, B),
    "entrance21": (178, A),
    "down21a": (185.2, A), "turn21": (191.4, A), "down21b": (198.1, A),
}
RELAY = "/stairwell_benchmark/tracking"


class Recorder(PlannerNode):
    """Observe the production worker's exact inputs and the ROS path and status outputs."""

    def __init__(self, pool, observer, output, stream):
        """Bind a private status relay and a goal publisher to the unmodified planner."""
        super().__init__(pool)
        self.output = output
        self.stream = stream
        self.name_key = None
        self.tracking = self.forwarded = None
        self.schedule = iter(SCHEDULE.items())
        self.upcoming = next(self.schedule)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.relay = observer.create_publisher(String, RELAY, qos)
        self.goals = observer.create_publisher(PoseStamped, "/global_planning/goal", 1)
        observer.create_subscription(String, "/localization/status", self.track, qos)
        observer.create_subscription(String, "/global_planning/status", self.status, 30)
        observer.create_subscription(PathMessage, "/global_planning/path", self.path, 30)
        self.create_timer(0.02, self.drive)

    def seconds(self):
        """Read the planner's simulation clock in seconds."""
        return self.get_clock().now().nanoseconds / 1e9

    def log_event(self, kind, **fields):
        """Persist events in callback order even when several share the same clock tick."""
        row = dict(time_s=self.seconds(), case=self.name_key, event=kind, **fields)
        print(json.dumps(row, allow_nan=False), file=self.stream, flush=True)

    def track(self, msg):
        """Record real localization status independently of the injected interruption."""
        self.tracking = msg.data
        self.log_event("localization", state=msg.data)

    def drive(self):
        """Inject a two-second loss for the planner only, then send scheduled goals."""
        now = self.seconds()
        state = "lost" if 8 <= now < 10 else self.tracking
        if state is not None and state != self.forwarded:
            if self.forwarded == "lost" and self.name_key == "before_loss":
                self.name_key = "recovery"
            self.relay.publish(String(data=state))
            self.log_event("relay", state=state)
            self.forwarded = state
        if self.upcoming is None or now < self.upcoming[1][0]:
            return
        self.name_key, (scheduled, xyz) = self.upcoming
        self.upcoming = next(self.schedule, None)
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = xyz
        msg.pose.orientation.w = 1.0
        self.log_event("goal", scheduled_s=scheduled, goal=pose_values(msg))
        self.goals.publish(msg)

    def submit(self, request):
        """Capture the pose actually accepted by PlanningSession before dispatch."""
        self.log_event("request", start=request.start, goal=request.goal, pose_s=self.bridge.session._stamp)
        super().submit(request)

    def status(self, msg):
        """Record terminal results, including failures and withdrawals."""
        self.log_event("status", state=msg.data)
        if msg.data in ("succeeded", "no_path", "failed"):
            print(self.name_key, self.seconds(), msg.data, flush=True)

    def path(self, msg):
        """Retain the published ROS path and log each empty withdrawal separately."""
        if msg.header.frame_id != "map" or any(p.header.frame_id != "map" for p in msg.poses):
            raise ValueError("Unexpected path frame.")
        stamp = msg.header.stamp
        self.log_event("path", size=len(msg.poses), published_s=stamp.sec + stamp.nanosec / 1e9)
        if msg.poses:
            with (self.output / f"{self.name_key}.csv").open("x") as stream:
                np.savetxt(stream, [pose_values(p) for p in msg.poses], delimiter=",",
                           header="x,y,z,qx,qy,qz,qw", comments="")


def capture(root, scan=False, trials=None, sensor_seed=None):
    """Start the standard localization benchmark after the planner is subscribed."""
    algorithm = "pct_planner_original"
    profile = yaml.safe_load((CONFIG / f"experiments/{algorithm}.yaml").read_text())
    profile["use_sim_time"] = True
    profile["map"]["path"] = "map/map.pickle"
    (root / "planning.yaml").write_text(yaml.safe_dump(profile, sort_keys=False))
    shutil.copyfile(CONFIG / f"algorithms/{algorithm}.yaml", root / "algorithm.yaml")
    source = Path(os.environ["D1_SLAM_WS"]) / "pct_planner/byangw"
    parameters = dict(experiment_config=root / "planning.yaml", pct_root=source,
                      algorithm_config=root / "algorithm.yaml", use_sim_time="true")
    args = ["--ros-args", "-r", f"/localization/status:={RELAY}"]
    for key, value in parameters.items():
        args.extend(["-p", f"{key}:={value}"])
    with ExitStack() as stack:
        rclpy.init(args=args)
        stack.callback(rclpy.try_shutdown)
        observer = rclpy.create_node("joint_benchmark", use_global_arguments=False)
        stack.callback(observer.destroy_node)
        pool = stack.enter_context(ProcessPoolExecutor(1, mp_context=multiprocessing.get_context("spawn")))
        stream = stack.enter_context((root / "events.jsonl").open("x"))
        planner = Recorder(pool, observer, root / "paths", stream)
        stack.callback(planner.destroy_node)
        executor = SingleThreadedExecutor()
        stack.callback(executor.shutdown)
        executor.add_node(observer)
        executor.add_node(planner)
        workers = {}
        if scan or trials:
            from stairwell_scan import start_scan

            if scan:
                workers["local"] = start_scan(root, stack, observer, planner.seconds, RELAY)
            for name, (algorithm, params) in (trials or {}).items():
                workers[f"local_{name}"] = start_scan(root, stack, observer, planner.seconds, RELAY,
                                                      name=name, algorithm=algorithm, parameters=params)
        log = stack.enter_context((root / "localization.log").open("x"))
        command = [sys.executable, Path(__file__).with_name("benchmark_localization.py"), "dog_floors",
                   "--algorithm", "fast_lio_localization2", "--output-dir", root]
        if sensor_seed is not None:
            command.extend(["--sensor-seed", str(sensor_seed)])
        proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            while proc.poll() is None:
                executor.spin_once(timeout_sec=0.1)
                for folder, worker in workers.items():
                    if worker.poll() is not None:
                        raise RuntimeError(f"SCAN adapter stopped unexpectedly. See {folder}/scan.log.")
            if proc.returncode:
                raise RuntimeError(f"Localization pass failed. See {log.name}.")
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=40)


def main():
    """Require a fresh run and matching trusted PCD and tomogram inputs."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--pcd", type=Path)
    parser.add_argument("--tomogram", type=Path, help="Trusted original PCT pickle.")
    local = parser.add_mutually_exclusive_group()
    local.add_argument("--scan", action="store_true", help="Run SCAN on the live localization and PCT topics.")
    local.add_argument("--scan-sweep", type=Path, help="Run paired SCAN parameter trials from a YAML file.")
    parser.add_argument("--map-stance", choices=["home", "standing"], default="standing",
                        help="Stance used to collect the prior map, independent of the current replay stance.")
    parser.add_argument("--score-only", action="store_true", help="Rescore a trusted completed run.")
    parser.add_argument("--sensor-seed", type=int, help="Override the acquisition seed for localization replay.")
    args = parser.parse_args()
    if args.sensor_seed is not None and (args.score_only or args.sensor_seed < 0):
        parser.error("Provide a nonnegative sensor seed only for a new capture.")
    root = args.output.resolve()
    if not args.score_only:
        if args.pcd is None or args.tomogram is None:
            parser.error("Provide --pcd and --tomogram for a new benchmark.")
        with args.tomogram.open("rb") as stream:
            data = pickle.load(stream)
        if data["source_pcd_sha256"] != hashlib.sha256(args.pcd.read_bytes()).hexdigest():
            parser.error("The selected tomogram was not generated from this PCD.")
        trials = None
        if args.scan_sweep:
            from tune_scan import load_trials

            trials = load_trials(args.scan_sweep)
        (root / "map").mkdir(parents=True)
        (root / "paths").mkdir()
        shutil.copyfile(args.pcd, root / "map/map.pcd")
        shutil.copyfile(args.tomogram, root / "map/map.pickle")
        model, _ = collision_scene(args.map_stance)
        heights = dict(map_stance=args.map_stance, map_base_height_m=float(model.key(args.map_stance).qpos[2]),
                       replay_base_height_m=float(model.key("standing").qpos[2]))
        (root / "map/stance.json").write_text(json.dumps(heights, indent=2) + "\n")
        if trials:
            shutil.copyfile(args.scan_sweep, root / "scan_trials.yaml")
        capture(root, args.scan, trials, args.sensor_seed)
    from score_stairwell_joint import score
    score(root, SCHEDULE)
    if (root / "local/events.jsonl").is_file():
        from score_stairwell_scan import score as score_scan
        score_scan(root)
    if (root / "scan_trials.yaml").is_file():
        from score_stairwell_scan import evaluate

        evaluate(root)


if __name__ == "__main__":
    main()
