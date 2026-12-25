#!/usr/bin/env python3
"""Run TRON2 mapping or compare localizers on a prepared MVSim scene."""

import argparse
from contextlib import ExitStack
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
import yaml

from d1_max_slam.algorithms.fast_lio_localization.profile import ORIGINAL, TRON2, sensor_transforms
from evaluate_slam import NS_PER_SECOND, TRUTH, load_tum_poses, stamp, trajectory_metrics


ROOT = Path(__file__).resolve().parents[2]
SCENES = ROOT / "sim/scenes/d1_max_slam/MVSim-SLAM-Bench"
MAP_ROUTES = {"office": "walk", "stairwell": "dog_floors"}
ROUTES = {
    "walk": ("office", "walk.yaml"),
    "spins": ("office", "config.yaml"),
    "dog_floors": ("stairwell", "config.yaml"),
}
CONFIG = ROOT / "src/d1_max_slam/config"
LIDAR = ROOT / "sim/robots/d1_max/d1_max_lidar.yaml"
SCAN_NS = NS_PER_SECOND // 10


def select_route(stage, scene, folder):
    """Resolve full routes and keep new queries and rescoring on the recorded map's scene."""
    metrics = folder.parent / "map/metrics.json"
    if metrics.is_file():
        previous = json.loads(metrics.read_text())
        # Older office benchmarks recorded only the route, not the scene.
        recorded = previous.get("scene")
        if not recorded and previous.get("route") in ROUTES:
            recorded = ROUTES[previous["route"]][0]
        if recorded and recorded not in MAP_ROUTES:
            raise ValueError(f"Unrecognized scene in {metrics}: {recorded}.")
        if scene and recorded and scene != recorded:
            raise ValueError(f"The selected map belongs to {recorded}, not {scene}.")
        scene = scene or recorded
    route = MAP_ROUTES[scene or "office"] if stage == "map" else stage
    if scene and ROUTES[route][0] != scene:
        raise ValueError(f"Route {route} does not belong to {scene}.")
    return route


def trajectory_path(route):
    """Locate the full 200 Hz TUM file independently of the ROS launch directory."""
    return SCENES / ROUTES[route][0] / f"{route}.gt_200hz.tum"


def front_offset():
    """Return the front LiDAR origin in base coordinates, in meters."""
    mount = yaml.safe_load((CONFIG / "calibration/d1_max_lidar.yaml").read_text())
    return np.asarray(mount["transforms"]["rslidar_head"])[:3, 3]


def start_pose(route):
    """Express the known starting base pose in this scene's mapping frame."""
    def first(name):
        """Read just the first pose of an official MVSim route."""
        with trajectory_path(name).open(encoding="utf-8") as stream:
            row = next(line for line in stream if line.strip() and not line.startswith("#"))
        values = np.fromstring(row, sep=" ")
        # The simulator resets both initial heights to D1's standing height.
        return np.array([*values[1:3], 0.0]), Rotation.from_quat(values[4:])

    scene, _ = ROUTES[route]
    origin, heading = first(MAP_ROUTES[scene])
    start, attitude = first(route)
    return heading.inv().apply(start - origin) - front_offset(), heading.inv() * attitude


def replay_height_offset(route, folder):
    """Read the fixed Z offset for a stairwell prior acquired in a different stance."""
    record = folder.parent / "map/stance.json"
    if route != "dog_floors" or folder.name == "map" or not record.is_file():
        return 0.0
    heights = json.loads(record.read_text())
    return heights["replay_base_height_m"] - heights["map_base_height_m"]


def experiment(route, folder, algorithm=TRON2, sensor_seed=None):
    """Write the stage inputs and return a ROS launch command for the full route."""
    mapping = folder.name == "map"
    name = "fast_lio" if mapping else algorithm
    profile = yaml.safe_load((CONFIG / f"experiments/{name}.yaml").read_text())
    if not mapping:
        position, orientation = start_pose(route)
        position[2] += replay_height_offset(route, folder)
        profile["map"]["path"] = "../map/map.pcd"
        profile["initial_pose"] = {"mode": "manual", "position": position.tolist(),
                                   "orientation": orientation.as_quat().tolist()}
    lidar = yaml.safe_load(LIDAR.read_text())
    if profile["algorithm"] != name or profile["lidar"] != "front" or profile["source"] != "simulation":
        raise ValueError(f"Expected the {name} front LiDAR simulation profile.")
    if lidar["scan_hz"] != 10:
        raise ValueError("This benchmark requires the 10 Hz front Airy simulation.")
    if not mapping and (profile["map"]["origin"] != "pcd" or profile["map"]["frame"] != "map"
                        or profile["base_frame"] != "base_link" or profile["odom_frame"] != "odom"
                        or not profile["publish_tf"]):
        raise ValueError("This benchmark requires the native map and map -> odom -> base_link TF.")
    if mapping:
        lidar["acquisition"]["seed"] += 1
    elif sensor_seed is not None:
        lidar["acquisition"]["seed"] = sensor_seed
    for filename, data in (("experiment.yaml", profile), ("lidar.yaml", lidar)):
        (folder / filename).write_text(yaml.safe_dump(data, sort_keys=False))
    scene, config = ROUTES[route]
    return [
        "ros2", "launch", "d1_max_slam", "experiment.launch.py",
        f"experiment_config:={folder / 'experiment.yaml'}", f"scene_config:={SCENES / scene / config}",
        f"lidar_config:={folder / 'lidar.yaml'}", f"slam_output:={folder}",
    ]


def write_pose(stream, ns, position, quaternion):
    """Write a TUM row without discarding the sensor timestamp's subsecond part."""
    print(f"{ns / NS_PER_SECOND:.9f}", position.x, position.y, position.z,
          quaternion.x, quaternion.y, quaternion.z, quaternion.w, file=stream)


def capture(node, stack, folder, mapping):
    """Subscribe before launch and record truth independently of the estimator."""
    def output(filename):
        """Open a buffered result file owned by the current experiment."""
        return stack.enter_context((folder / filename).open("w", encoding="utf-8"))

    truth, odometry = output("truth.tum"), output("odometry.tum")
    progress = {"truth": 0, "odometry": 0, "clock": 0}

    def on_truth(msg):
        """Count the exact scan times delivered by the simulation."""
        progress["truth"] = stamp(msg)
        write_pose(truth, stamp(msg), msg.pose.position, msg.pose.orientation)

    def on_odometry(msg):
        """Record native IMU poses during mapping and local base poses during queries."""
        progress["odometry"] = stamp(msg)
        pose = msg.pose.pose
        write_pose(odometry, stamp(msg), pose.position, pose.orientation)

    node.create_subscription(PoseStamped, TRUTH, on_truth, 100)
    node.create_subscription(Odometry, "/Odometry" if mapping else "/localization/odometry", on_odometry, 100)
    if not mapping:
        poses, transforms, states = output("pose.tum"), output("map_to_odom.tum"), output("status.txt")

        def on_clock(msg):
            """Time the status transitions in the simulation clock domain."""
            progress["clock"] = msg.clock.sec * NS_PER_SECOND + msg.clock.nanosec

        def on_tf(msg):
            """Keep accepted map corrections at original odometry timestamps."""
            for item in msg.transforms:
                if (item.header.frame_id, item.child_frame_id) == ("map", "odom"):
                    write_pose(transforms, stamp(item), item.transform.translation, item.transform.rotation)

        def on_status(msg):
            """Log the latest simulation clock at each reported state change."""
            print(f"{progress['clock'] / NS_PER_SECOND:.6f}", msg.data, file=states, flush=True)

        def on_pose(msg):
            """Retain the actual fused topic including its publication timestamp."""
            write_pose(poses, stamp(msg), msg.pose.position, msg.pose.orientation)

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Clock, "/clock", on_clock, qos_profile_sensor_data)
        node.create_subscription(String, "/localization/status", on_status, qos)
        node.create_subscription(TFMessage, "/tf", on_tf, 100)
        node.create_subscription(PoseStamped, "/localization/pose", on_pose, 100)
    return progress


def save_map(node):
    """Call the upstream writer after the last complete scan and check its response."""
    client = node.create_client(Trigger, "/map_save")
    if not client.wait_for_service(timeout_sec=5):
        raise RuntimeError("Mapping service unavailable.")
    request = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, request, timeout_sec=120)
    if not request.done() or not request.result().success:
        raise RuntimeError("The TRON2 map writer failed or timed out.")
    print(request.result().message, flush=True)


def run(route, folder, algorithm, sensor_seed=None):
    """Launch the selected experiment and stop only this run after its final scan."""
    mapping = folder.name == "map"
    times = np.loadtxt(trajectory_path(route), usecols=0)
    end = round((times[-1] - times[0]) * NS_PER_SECOND) // SCAN_NS * SCAN_NS
    command = experiment(route, folder, algorithm, sensor_seed)
    with ExitStack() as stack:
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("mvsim_benchmark")
        stack.callback(node.destroy_node)
        progress = capture(node, stack, folder, mapping)
        log = stack.enter_context((folder / "launch.log").open("w", encoding="utf-8"))
        proc = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        last, deadline = 0, time.monotonic() + 90
        try:
            while progress["truth"] < end:
                rclpy.spin_once(node, timeout_sec=0.25)
                if proc.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f"Simulation stalled. See {folder / 'launch.log'}.")
                if progress["truth"] >= last + 10 * NS_PER_SECOND:
                    last = progress["truth"]
                    if mapping and not progress["odometry"]:
                        raise RuntimeError(f"No mapper output. See {folder / 'launch.log'}.")
                    deadline = time.monotonic() + 90
                    print(f"{folder.name} ({route}): {last / NS_PER_SECOND:.1f} s", flush=True)
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            if not progress["odometry"]:
                raise RuntimeError("No odometry received.")
            if mapping:
                save_map(node)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=30)


def compose(parent, child):
    """Compose two parent-to-child poses, each represented by translation and rotation."""
    return parent[0] + parent[1].apply(child[0]), parent[1] * child[1]


def scan_poses(poses):
    """Match scan-end stamps to the 10 Hz grid within one millisecond, without gap filling."""
    result = {}
    for ns, pose in poses.items():
        key = round(ns / SCAN_NS) * SCAN_NS
        if abs(key - ns) > 1_000_000:
            continue
        if key in result:
            raise ValueError(f"Duplicate pose for scan at {key} ns.")
        result[key] = pose
    return result


def position_errors(reference, estimates):
    """Measure fixed-frame translation and angular errors on the provided timestamps."""
    if not estimates:
        return {"samples": 0}
    times = sorted(estimates)
    delta = np.array([estimates[t][0] - reference[t][0] for t in times])
    errors = np.linalg.norm(delta, axis=1)
    angles = np.rad2deg([(reference[t][1].inv() * estimates[t][1]).magnitude() for t in times])
    return {
        "samples": len(times), "position_rmse_m": float(np.sqrt(np.mean(errors**2))),
        "position_xyz_rmse_m": np.sqrt(np.mean(delta**2, axis=0)).tolist(),
        "position_p95_m": float(np.percentile(errors, 95)), "position_max_m": float(errors.max()),
        "max_error_at_s": times[int(np.argmax(errors))] / NS_PER_SECOND,
        "rotation_rmse_deg": float(np.sqrt(np.mean(angles**2))),
    }


def scan_scores(truth, poses):
    """Report both the established SLAM trajectory scores and errors without a fitted transform."""
    matched = {t: poses[t] for t in sorted(poses.keys() & truth.keys())}
    if len(matched) >= 3:
        benchmark = trajectory_metrics(truth, matched)[2]
    else:
        benchmark = {"truth_samples": len(truth), "matched_poses": len(matched),
                     "trajectory_coverage": len(matched) / len(truth)}
    steps = [(np.linalg.norm(matched[t][0] - matched[t - SCAN_NS][0]), t)
             for t in matched if t - SCAN_NS in matched]
    result = {"benchmark": benchmark, "fixed_frame": position_errors(truth, matched)}
    if steps:
        distance, instant = max(steps)
        actual = np.linalg.norm(truth[instant][0] - truth[instant - SCAN_NS][0])
        result.update(largest_step_m=float(distance), largest_step_at_s=instant / NS_PER_SECOND,
                      truth_step_at_largest_step_m=float(actual))
    return result


def read_optional(path):
    """Represent an empty output stream as missing coverage, including failed initialization."""
    return load_tum_poses(path) if path.stat().st_size else {}


def published_poses(path):
    """Keep the last fused pose per simulation tick without overweighting repeated publications."""
    if not path.stat().st_size:
        return {}, 0
    rows = np.loadtxt(path, ndmin=2)
    if rows.shape[1] != 8 or not np.isfinite(rows).all():
        raise ValueError("Expected finite TUM rows for the published poses.")
    times = np.rint(rows[:, 0] * NS_PER_SECOND).astype(np.int64)
    if np.any(np.diff(times) < 0):
        raise ValueError("Fused pose time moved backwards.")
    rotations = Rotation.from_quat(rows[:, 4:])
    poses = {t: (row[1:4], r) for t, row, r in zip(times, rows, rotations, strict=True)}
    return poses, len(rows)


def route_truth(source, times, observed):
    """Validate the recorded truth and use the official route for every scheduled scan.

    All scan times coincide with 200 Hz source samples. The simulator shifts
    height once to match the robot's standing pose. Dropped monitoring messages
    must not shrink the coverage denominator or remove difficult intervals.
    """
    if not np.array_equal(times, np.arange(len(times)) * 5_000_000):
        raise ValueError("Expected the official 200 Hz MVSim time grid.")
    grid = times[20::20]
    if not observed or max(observed) != grid[-1] or any(t % SCAN_NS for t in observed):
        raise ValueError("Missing final scan or unexpected simulation timestamps.")
    first = min(observed)
    world = source[:, 1:4].copy()
    world[:, 2] += observed[first][0][2] - world[first // 5_000_000, 2]
    sampled = zip(grid, world[20::20], Rotation.from_quat(source[20::20, 4:]), strict=True)
    truth = {t: (p, r) for t, p, r in sampled}
    for t, (p, r) in observed.items():
        expected, rotation = truth[t]
        if np.linalg.norm(expected - p) > 1e-6 or (rotation.inv() * r).magnitude() > 1e-6:
            raise ValueError(f"Recorded truth disagrees with the MVSim route at {t} ns.")
    return truth, world


def write_errors(folder, reference, local, global_tf):
    """Export one row per truth scan, leaving missing body or map estimates as NaN."""
    with (folder / "errors.csv").open("w", encoding="utf-8") as stream:
        print("time_s,truth_x,truth_y,truth_z,local_x,local_y,local_z,tf_x,tf_y,tf_z,local_error_m,tf_error_m",
              file=stream)
        for t, (position, _) in reference.items():
            estimate, corrected = (poses[t][0] if t in poses else np.full(3, np.nan)
                                   for poses in (local, global_tf))
            print(t / NS_PER_SECOND, *position, *estimate, *corrected, np.linalg.norm(position - estimate),
                  np.linalg.norm(position - corrected), sep=",", file=stream)


def local_origin(algorithm, start, orientation):
    """Place the independent LIO baseline using only the prescribed starting pose."""
    if algorithm == ORIGINAL:
        # Original FAST-LIO initializes its IMU axes at identity. The Airy
        # mount has a 90-degree pitch even when the robot stands level.
        _, imu_from_base = sensor_transforms(CONFIG / "algorithms/fast_lio_hku.yaml", "simulation",
                                             CONFIG / "calibration/d1_max_lidar.yaml", "base_link")
        base_from_imu = np.linalg.inv(imu_from_base)
        return compose((start, orientation),
                       (base_from_imu[:3, 3], Rotation.from_matrix(base_from_imu[:3, :3])))
    # LimX initializes a gravity-aligned odometry frame at the LiDAR.
    return start + orientation.apply(front_offset()), orientation


def score(folder, route):
    """Evaluate full-route body poses with no feedback of truth to the running pipeline."""
    mapping = folder.name == "map"
    algorithm = yaml.safe_load((folder / "experiment.yaml").read_text())["algorithm"]
    scene = ROUTES[route][0]
    received = load_tum_poses(folder / "truth.tum")
    source = np.loadtxt(trajectory_path(route))
    times = np.rint((source[:, 0] - source[0, 0]) * NS_PER_SECOND).astype(np.int64)
    truth, world = route_truth(source, times, received)
    start, orientation = start_pose(route)
    offset = replay_height_offset(route, folder)
    start[2] += offset
    axis = orientation * Rotation.from_quat(source[0, 4:]).inv()
    origin = start - axis.apply(world[0])
    reference = {t: compose((origin, axis), pose) for t, pose in truth.items()}
    raw = read_optional(folder / "odometry.tum")
    metadata = {
        "algorithm": algorithm,
        "scene": scene, "route": route, "duration_s": times[-1] / NS_PER_SECOND,
        "initial_base_height_m": float(world[0, 2]),
        "map_base_height_m": float(world[0, 2] - offset),
        "truth_received": len(received), "truth_scans": len(truth),
        "truth_not_received_s": [t / NS_PER_SECOND for t in truth if t not in received],
        "scene_sha256": hashlib.sha256((SCENES / scene / "scene.xml").read_bytes()).hexdigest(),
        "route_sha256": hashlib.sha256(trajectory_path(route).read_bytes()).hexdigest(),
        "map_sha256": hashlib.sha256((folder.parent / "map/map.pcd").read_bytes()).hexdigest(),
    }
    if mapping:
        _, transform = sensor_transforms(CONFIG / "algorithms/fast_lio.yaml", "simulation",
                                         CONFIG / "calibration/d1_max_lidar.yaml", "base_link")
        imu_from_base = transform[:3, 3], Rotation.from_matrix(transform[:3, :3])
        body = scan_poses({t: compose(pose, imu_from_base) for t, pose in raw.items()})
        write_errors(folder, reference, body, {})
        return {**metadata, "mapping_odometry": scan_scores(reference, body)}

    local_to_map = local_origin(algorithm, start, orientation)
    corrections = read_optional(folder / "map_to_odom.tum")
    local = scan_poses({t: compose(local_to_map, pose) for t, pose in raw.items()})
    global_tf = scan_poses({t: compose(corrections[t], pose) for t, pose in raw.items() if t in corrections})
    write_errors(folder, reference, local, global_tf)

    # Fusion republishes the latest estimate at its own time. Evaluate it
    # separately at the official 200 Hz timestamps, not as extra LiDAR scans.
    published, count = published_poses(folder / "pose.tum")
    base = {t: compose((origin, axis), (p, Rotation.from_quat(row[4:])))
            for t, p, row in zip(times, world, source, strict=True) if t in published}
    published_at_truth = {t: published[t] for t in base}
    states = [line.split() for line in (folder / "status.txt").read_text().splitlines()]
    changes = [(float(instant), state) for instant, state in states]
    lost = sum((changes[i + 1][0] if i + 1 < len(changes) else times[-1] / NS_PER_SECOND) - start_s
               for i, (start_s, state) in enumerate(changes) if state == "lost")
    return {
        **metadata,
        "first_pose_s": min(published) / NS_PER_SECOND if published else None,
        "lost_count": sum(state == "lost" for _, state in changes), "lost_s": round(lost, 3),
        "map_tf": scan_scores(reference, global_tf), "local_odometry": scan_scores(reference, local),
        "local_on_global_scans": position_errors(reference, {t: local[t] for t in global_tf}),
        "published_pose": {"total": count, "repeated_stamps": count - len(published),
                           **position_errors(base, published_at_truth)},
    }


def main():
    """Create a new stage directory and capture or rescore one benchmark pass."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=["map", *ROUTES])
    parser.add_argument("--scene", choices=MAP_ROUTES,
                        help="Mapping scene (default: office). Localization routes select their own scene.")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--algorithm", choices=[TRON2, ORIGINAL], default=TRON2,
                        help="Localization backend for the selected route. Rescoring uses the recorded experiment.")
    parser.add_argument("--score-only", action="store_true")
    parser.add_argument("--sensor-seed", type=int, help="Override the acquisition seed for localization replay.")
    args = parser.parse_args()
    if args.sensor_seed is not None and (args.stage == "map" or args.score_only or args.sensor_seed < 0):
        parser.error("Provide a nonnegative sensor seed only for a new localization run.")
    folder = args.output_dir.resolve() / args.stage
    try:
        route = select_route(args.stage, args.scene, folder)
    except ValueError as error:
        parser.error(str(error))
    if not args.score_only:
        if args.stage == "map" and args.algorithm != TRON2:
            parser.error("The map stage uses TRON2 mapping. Select a localization route to change backend.")
        if args.algorithm == TRON2 and os.environ.get("D1_FAST_LIO_VARIANT", "tron2") != "tron2":
            parser.error("Load the TRON2 overlay for this benchmark.")
        if folder.exists():
            parser.error(f"Choose a new result directory. Stage already exists: {folder}.")
        if args.stage != "map" and not (folder.parent / "map/map.pcd").is_file():
            parser.error("Run the map stage or provide a prepared map for this scene at map/map.pcd.")
        folder.mkdir(parents=True, exist_ok=False)
        run(route, folder, args.algorithm, args.sensor_seed)
    metrics = score(folder, route)
    text = json.dumps(metrics, indent=2, allow_nan=False)
    (folder / "metrics.json").write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
