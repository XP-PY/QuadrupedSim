"""Record SCAN's public ROS outputs alongside the live stairwell benchmark."""

import json
from pathlib import Path
import shutil
import signal
import subprocess

from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Path as PathMessage
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from trajectory_msgs.msg import MultiDOFJointTrajectory
import yaml

from stairwell_planning import CONFIG


def seconds(stamp):
    """Return a native time or trajectory offset in seconds."""
    return stamp.sec + stamp.nanosec / 1e9


def start_scan(root, stack, observer, now, relay, *, name=None, algorithm="scan_planner", parameters=None):
    """Start the production SCAN adapter and record all observed outputs in callback order.

    Args:
        root: Fresh benchmark directory with the global query configuration.
        stack: Owner of the event stream, native log and adapter lifetime.
        observer: Independent ROS node without the global planner's argument overrides.
        now: Callable returning simulation time in seconds.
        relay: Localization status topic shared by both planners for the loss test.
        name: Optional trial name for isolated ROS outputs and recording folders.
        algorithm: SCAN experiment selecting the native installation.
        parameters: Complete native YAML for a trial, or None for the installed defaults.

    Returns:
        Running adapter process, stopped before leaving the capture context.
    """
    folder = root / (f"local_{name}" if name else "local")
    (folder / "trajectories").mkdir(parents=True)
    profile = yaml.safe_load((CONFIG / "experiments" / f"{algorithm}.yaml").read_text())
    if profile["algorithm"] != algorithm:
        raise ValueError("SCAN experiment does not select the requested algorithm.")
    if not profile["use_sim_time"] or profile["map_frame"] != "map" or profile["base_frame"] != "base_link":
        raise ValueError("The benchmark requires map, base_link and the simulation clock.")
    shutil.copyfile(CONFIG / "experiments" / profile["lidar_extrinsics"], folder / "mount.yaml")
    profile["lidar_extrinsics"] = "mount.yaml"
    experiment = folder / "experiment.yaml"
    experiment.write_text(yaml.safe_dump(profile, sort_keys=False))
    settings = folder / "algorithm.yaml"
    if parameters is None:
        shutil.copyfile(CONFIG / "algorithms" / f"{algorithm}.yaml", settings)
    else:
        settings.write_text(yaml.safe_dump(parameters, sort_keys=False))
    stream = stack.enter_context((folder / "events.jsonl").open("x"))
    log = stack.enter_context((folder / "scan.log").open("x"))
    sequence = 0

    def event(kind, **fields):
        """Keep receipt times separate from the planner's native trajectory timestamps."""
        print(json.dumps(dict(time_s=now(), event=kind, **fields), allow_nan=False), file=stream, flush=True)

    def trajectory(msg):
        """Save each nonempty trajectory and preserve empty withdrawals in the event stream."""
        nonlocal sequence
        if msg.header.frame_id != "map" or msg.joint_names != ["base_link"]:
            raise ValueError("Unexpected local trajectory frame or joint.")
        name = None
        if msg.points:
            sequence += 1
            name = f"trajectories/{sequence:04d}.csv"
            rows = []
            for point in msg.points:
                transform, = point.transforms
                p, q = transform.translation, transform.rotation
                rows.append([seconds(point.time_from_start), p.x, p.y, p.z, q.x, q.y, q.z, q.w])
            np.savetxt(folder / name, rows, delimiter=",", header="offset_s,x,y,z,qx,qy,qz,qw", comments="")
        event("trajectory", size=len(msg.points), start_s=seconds(msg.header.stamp), file=name)

    retained = QoSProfile(depth=30, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    prefix = f"/scan_trials/{name}" if name else "/local_planning"
    remaps = []
    if name:
        for topic in ("status", "replan_request", "path", "trajectory", "obstacles"):
            remaps.extend(["-r", f"/local_planning/{topic}:={prefix}/{topic}"])
    observer.create_subscription(String, f"{prefix}/status", lambda m: event("status", state=m.data), retained)
    observer.create_subscription(Bool, f"{prefix}/replan_request", lambda m: event("replan", value=m.data),
                                 retained)
    observer.create_subscription(PathMessage, f"{prefix}/path",
                                 lambda m: event("path", size=len(m.poses), start_s=seconds(m.header.stamp)), retained)
    observer.create_subscription(MultiDOFJointTrajectory, f"{prefix}/trajectory", trajectory, retained)
    binary = Path(get_package_prefix("d1_max_slam")) / "lib/d1_max_slam/scan_planner_adapter"
    proc = subprocess.Popen([
        str(binary), "--ros-args", "-p", "use_sim_time:=true", "-p", f"experiment_config:={experiment}",
        "-p", f"algorithm_config:={settings}", "-r", f"/localization/status:={relay}", *remaps,
    ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def stop():
        """Give the adapter a chance to reap its route worker on success or early exit."""
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=15)

    stack.callback(stop)
    return proc
