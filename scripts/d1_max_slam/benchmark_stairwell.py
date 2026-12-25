#!/usr/bin/env python3
"""Replay one fixed D1 Max front Airy acquisition through either FAST-LIO mapper."""

import argparse
import csv
import hashlib
import json
import os
import select
import shutil
import signal
import subprocess
import time
from contextlib import ExitStack
from pathlib import Path
from threading import Event
from types import SimpleNamespace

import numpy as np
import rclpy
import yaml
from benchmark_localization import CONFIG, LIDAR, SCENES, stamp, write_pose
from d1_max_slam.algorithms.fast_lio.points import (
    convert_scan,
    simulated_robosense_scan,
)
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2, PointField

SCENE = SCENES / "stairwell"
FRONT = "rslidar_head"
TICK = 5_000_000
LIDAR_TOPIC = "/d1_max_slam/fast_lio/points"
IMU_TOPIC = "/front_lidar/imu"


def encode(message, variant):
    """Apply the same point conversion and header convention as the ROS Airy bridge."""
    if variant == "tron2":
        start, points = simulated_robosense_scan(message)
    else:
        start, points = convert_scan(message, "simulation")
    types = {"ring": PointField.UINT16, "timestamp": PointField.FLOAT64}
    fields = [PointField(name=key, offset=offset, count=1, datatype=types.get(key, PointField.FLOAT32))
              for key, (_, offset) in points.dtype.fields.items()]
    cloud = PointCloud2(height=1, width=len(points), fields=fields, point_step=points.itemsize,
                        row_step=points.nbytes, data=points.tobytes(), is_dense=True)
    cloud.header.frame_id = message.header.frame_id
    cloud.header.stamp.sec, cloud.header.stamp.nanosec = divmod(start, 1_000_000_000)
    return start, serialize_message(cloud)


def scene_config():
    """Resolve dog_floors geometry and motion relative to the scene directory."""
    scene = yaml.safe_load((SCENE / "config.yaml").read_text())
    for key in ("environment", "trajectory_tum"):
        scene[key] = SCENE / scene[key]
    return scene


def prepare(root, seed=None):
    """Generate both input layouts once, before any timed run or mapper is started."""
    from d1_max_slam.simulation import Simulation

    reference = root / "reference"
    reference.mkdir(parents=True, exist_ok=False)
    shutil.copyfile(CONFIG / "calibration/d1_max_lidar.yaml", reference / "extrinsics.yaml")
    for name in ("config.yaml", "DATA_LICENSE.md", "SOURCE_LICENSE.txt"):
        shutil.copyfile(SCENE / name, reference / name)
    cache = reference / "cache"
    cache.mkdir()
    scene = scene_config()
    lidar = yaml.safe_load(LIDAR.read_text())
    lidar["acquisition"]["seed"] = lidar["acquisition"]["seed"] + 1 if seed is None else seed
    (reference / "lidar.yaml").write_text(yaml.safe_dump(lidar, sort_keys=False))
    if (lidar["scan_hz"], lidar["imu_hz"]) != (10, 200):
        raise ValueError("This replay requires 10 Hz scans and a 200 Hz IMU.")
    with ExitStack() as stack:
        node = Simulation(LIDAR.parent / "scene.xml", lidar, scene)
        stack.callback(node.destroy_node)
        truth = stack.enter_context((reference / "truth.tum").open("w"))
        scans = stack.enter_context((reference / "scans.csv").open("w"))
        imu = stack.enter_context((reference / "imu.cdr").open("wb"))
        print("seq,points,raw_sha256,hku_ns,hku_sha256,tron2_ns,tron2_sha256", file=scans)
        imu_size = 0

        def write_imu(message):
            """Stream fixed-width serialized messages without rounding their values."""
            nonlocal imu_size
            data = serialize_message(message)
            if imu_size and len(data) != imu_size:
                raise ValueError("Inconsistent serialized IMU message size.")
            imu_size = imu.write(data)

        def write_scan(message):
            """Record both conversions and the digest of their common source."""
            seq = stamp(message) // (20 * TICK)
            row = [seq, message.width, hashlib.sha256(message.data).hexdigest()]
            for variant in ("hku", "tron2"):
                start, data = encode(message, variant)
                (cache / f"{variant}-{seq}.cdr").write_bytes(data)
                row.extend([start, hashlib.sha256(data).hexdigest()])
            print(*row, sep=",", file=scans)
            if seq % 200 == 0:
                print(f"Cached {seq} scans.", flush=True)

        def write_truth(message):
            """Keep reference poses out of the sensor stream."""
            write_pose(truth, stamp(message), message.pose.position, message.pose.orientation)

        # Initialize both RNG streams normally, then skip unused rear ray jobs.
        node._batches = {FRONT: node._batches[FRONT]}
        node._cloud_publishers = {FRONT: SimpleNamespace(publish=write_scan)}
        node._imu_publishers = {FRONT: SimpleNamespace(publish=write_imu)}
        node._truth_publisher = SimpleNamespace(publish=write_truth)
        count = node._end_ns // (20 * TICK)
        for i in range(1, count * 20 + 1):
            node._publish_at(i * TICK, i % 20 == 0, True)
    info = {"scans": count, "imu": count * 20, "imu_bytes": imu_size, "stance": "standing",
            "sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                       for p in [LIDAR.parent / "robot.xml", scene["environment"], scene["trajectory_tum"],
                                 reference / "imu.cdr", reference / "scans.csv", reference / "truth.tum",
                                 reference / "lidar.yaml"]}}
    (reference / "inputs.json").write_text(json.dumps(info, indent=2) + "\n")


def clean_map(root):
    """Generate the independent dual-sensor reference with instantaneous clean scans."""
    from d1_max_slam.lidar_extrinsics import load_extrinsics
    from d1_max_slam.simulation import Simulation
    from evaluate_slam import add_voxels
    from score_stairwell import reference_poses, write_pcd

    folder = root / "reference"
    scene = scene_config()
    meta = json.loads((folder / "inputs.json").read_text())
    model_hash = meta["sha256"].get("robot.xml")
    if model_hash and model_hash != hashlib.sha256((LIDAR.parent / "robot.xml").read_bytes()).hexdigest():
        raise ValueError("Robot model changed. Prepare a new replay before generating a clean map.")
    for key in ("environment", "trajectory_tum"):
        path = scene[key]
        if hashlib.sha256(path.read_bytes()).hexdigest() != meta["sha256"][path.name]:
            raise ValueError(f"Scene input has changed: {path.name}.")
    lidar = yaml.safe_load((folder / "lidar.yaml").read_text())
    mounts = load_extrinsics(folder / "extrinsics.yaml")
    truth = reference_poses(folder)
    cells = set()

    def project(message):
        """Mask chassis returns before projection into the level reference frame."""
        transform = mounts[message.header.frame_id]
        xyz = np.frombuffer(message.data, dtype="<f4").reshape(-1, 3)
        base = xyz @ transform[:3, :3].T + transform[:3, 3]
        keep = np.linalg.norm(base, axis=1) >= 0.75
        add_voxels(cells, base[keep], truth[stamp(message)], 0.1)

    node = Simulation(LIDAR.parent / "scene.xml", lidar, scene, "clean")
    try:
        # Older recordings have no model digest. The first dog_floors scan is stationary.
        start_z = np.loadtxt(folder / "truth.tum", max_rows=1, usecols=3)
        if not np.isclose(start_z, node._standing_height, rtol=0, atol=1e-6):
            raise ValueError("Recorded stance differs from the current robot. Prepare a new replay.")
        node._cloud_publishers = {name: SimpleNamespace(publish=project) for name in mounts}
        for ns in sorted(truth):
            if ns % 500_000_000 == 0:
                node._publish_at(int(ns), True, False)
    finally:
        node.destroy_node()
    write_pcd(folder / "reference.pcd", (np.asarray(sorted(cells)) + 0.5) * 0.1)
    print(f"Saved {len(cells)} reference voxels.")


def play(reference, folder, variant, process, publishers, registered=None, ack=None):
    """Replay at sensor rate or wait for each registered cloud during parameter sweeps."""
    from concurrent.futures import ThreadPoolExecutor

    from rosgraph_msgs.msg import Clock

    points, imu, clock = publishers
    meta = json.loads((reference / "inputs.json").read_text())
    for name in ("imu.cdr", "scans.csv"):
        if hashlib.sha256((reference / name).read_bytes()).hexdigest() != meta["sha256"][name]:
            raise ValueError(f"Input checksum mismatch for {name}.")
    samples = (reference / "imu.cdr").read_bytes()
    width = meta["imu_bytes"]
    with (reference / "scans.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) != meta["scans"] or len(samples) != width * len(rows) * 20:
        raise ValueError("Truncated replay data.")

    def read_scan(seq):
        """Validate the cached payload before the scheduled publication."""
        data = (reference / "cache" / f"{variant}-{seq}.cdr").read_bytes()
        if hashlib.sha256(data).hexdigest() != rows[seq - 1][f"{variant}_sha256"]:
            raise ValueError(f"Bad checksum for scan {seq}.")
        return data

    ticks = os.sysconf("SC_CLK_TCK")
    stat = Path(f"/proc/{process.pid}/stat")
    with ThreadPoolExecutor(max_workers=1) as loader, (folder / "dispatch.csv").open("w") as out:
        print("seq,scheduled_ns,sent_ns,cpu_s,rss_bytes,max_imu_late_ns", file=out)
        upcoming = loader.submit(read_scan, 1)
        now = Clock()
        start = time.monotonic_ns() + 100_000_000
        for seq in range(1, len(rows) + 1):
            late = 0
            for i in range((seq - 1) * 20 + 1, seq * 20 + 1):
                ns = i * TICK
                if registered is None or seq <= 4:
                    due = start + ns
                    now.clock.sec, now.clock.nanosec = divmod(ns, 1_000_000_000)
                    time.sleep(max(0, due - time.monotonic_ns()) * 1e-9)
                    clock.publish(now)
                else:
                    due = time.monotonic_ns()
                late = max(late, time.monotonic_ns() - due)
                imu.publish(samples[(i - 1) * width:i * width])
                if ack is not None and i % 5 == 0 and (
                    not select.select([ack], [], [], 3)[0] or os.read(ack, 1) != b"i"
                ):
                    raise RuntimeError(f"No IMU receipt at {i}. Rebuild stairwell_trace.so.")
                if registered is not None and seq > 4 and i % 20 == 5:
                    # Tick the upstream timer after the scan and enough IMU data
                    # have arrived. Allow another tick if the scan callback ran late.
                    for extra in range(0, 15, 2):
                        now.clock.sec, now.clock.nanosec = divmod(ns + extra * TICK, 1_000_000_000)
                        clock.publish(now)
                        if registered.wait(timeout=0.05):
                            break
                    if not registered.wait(timeout=3):
                        raise RuntimeError(f"No registered cloud for scan {seq - 1}.")
            cloud = upcoming.result()
            if registered is not None:
                registered.clear()
            sent = time.monotonic_ns()
            points.publish(cloud)
            if seq < len(rows):
                upcoming = loader.submit(read_scan, seq + 1)
            stats = stat.read_text().split()
            cpu = (int(stats[13]) + int(stats[14])) / ticks
            print(seq, due, sent, cpu, int(stats[23]) * os.sysconf("SC_PAGE_SIZE"), late, sep=",", file=out)
            if seq % 300 == 0:
                print(f"Dispatched {seq} scans.", flush=True)
                out.flush()
        # Drain the final timer without adding or extrapolating any IMU data.
        for step in range(1, 61):
            now.clock.sec, now.clock.nanosec = divmod(ns + step * TICK, 1_000_000_000)
            time.sleep(TICK * 1e-9)
            clock.publish(now)


def run(root, trial, trace, *, settings=None, step=False):
    """Run the selected upstream executable with the dashboard's map writer policy."""
    import resource
    from concurrent.futures import ThreadPoolExecutor

    from ament_index_python.packages import get_package_prefix
    from benchmark_localization import save_map
    from d1_max_slam.algorithms.fast_lio.profile import (
        config_name,
        matching_overlay,
        use_tron2,
        validate_settings,
    )
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from registered_map import RegisteredMap
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu

    prefix = Path(get_package_prefix("fast_lio"))
    if not matching_overlay(prefix):
        raise RuntimeError("Load the selected FAST-LIO overlay first.")
    tron = use_tron2()
    variant = "tron2" if tron else "hku"
    if tron and (settings or step):
        raise ValueError("Parameter sweeps require the HKU overlay.")
    folder = root / ("tron2" if tron else "hku_cap") / f"run_{trial}"
    folder.mkdir(parents=True, exist_ok=False)
    config = yaml.safe_load((CONFIG / "algorithms" / config_name()).read_text())
    params = config["/**"]["ros__parameters"]
    for key, value in (settings or {}).items():
        group, _, name = key.rpartition(".")
        target = params[group] if group else params
        if type(target[name]) is not type(value) or value <= 0:
            raise ValueError(f"Invalid sweep value for {key}: {value!r}.")
        target[name] = value
    params["publish"].update(map_en=False, scan_publish_en=True)
    params["pcd_save"]["pcd_save_en"] = tron
    params["common"].update(lid_topic=LIDAR_TOPIC, imu_topic=IMU_TOPIC)
    validate_settings(params)
    path = folder / "fast_lio.yaml"
    path.write_text(yaml.safe_dump(config, sort_keys=False))
    command = [str(prefix / "lib/fast_lio/fastlio_mapping"), "--ros-args",
               "-r", "__node:=fast_lio_simulation", "--params-file", str(path), "-p", "use_sim_time:=true",
               "-p", f"map_file_path:={folder / 'map.pcd'}"]
    if tron:
        command.extend(["-p", f"pct_map_file_path:={folder / 'map.pct-source.pcd'}"])
    env = dict(os.environ, LD_PRELOAD=str(trace), D1_MAPPING_TRACE=str(folder / "trace.csv"))
    with ExitStack() as stack:
        node = rclpy.create_node("stairwell_replay")
        stack.callback(node.destroy_node)
        poses = stack.enter_context((folder / "odometry.tum").open("w"))
        log = stack.enter_context((folder / "mapper.log").open("w"))
        writer = RegisteredMap(folder, np.eye(3), preview_only=tron)
        capture_cpu = 0
        clouds = 0
        registered = Event() if step else None

        def record_pose(message):
            """Record unmodified IMU poses in the native camera_init frame."""
            pose = message.pose.pose
            write_pose(poses, stamp(message), pose.position, pose.orientation)

        def capture(message):
            """Account for the separate preview and HKU scan writer."""
            nonlocal capture_cpu, clouds
            begin = time.thread_time_ns()
            writer.capture(message)
            capture_cpu += time.thread_time_ns() - begin
            clouds += 1
            if registered is not None:
                registered.set()

        node.create_subscription(Odometry, "/Odometry", record_pose, 100)
        node.create_subscription(PointCloud2, "/cloud_registered", capture, qos_profile_sensor_data)
        publishers = (node.create_publisher(PointCloud2, LIDAR_TOPIC, qos_profile_sensor_data),
                      node.create_publisher(Imu, IMU_TOPIC, 100),
                      node.create_publisher(Clock, "/clock", qos_profile_sensor_data))
        ack, fds = None, ()
        if step:
            ack, fd = os.pipe()
            stack.callback(os.close, ack)
            stack.callback(os.close, fd)
            env["D1_IMU_ACK_FD"] = str(fd)
            fds = (fd,)
        proc = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, pass_fds=fds)
        try:
            deadline = time.monotonic() + 30
            while not (all(p.get_subscription_count() == 1 for p in publishers)
                       and node.count_publishers("/Odometry") == node.count_publishers("/cloud_registered") == 1):
                if time.monotonic() > deadline or proc.poll() is not None:
                    raise RuntimeError(f"Mapper discovery failed. Inspect {folder / 'mapper.log'}.")
                rclpy.spin_once(node, timeout_sec=0.1)
            time.sleep(1)
            with ThreadPoolExecutor(max_workers=1) as player:
                future = player.submit(play, root / "reference", folder, variant, proc, publishers, registered, ack)
                while not future.done():
                    rclpy.spin_once(node, timeout_sec=0.1)
                    if proc.poll() is not None:
                        raise RuntimeError("Mapper exited during replay.")
                future.result()
            deadline = time.monotonic() + 1
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            begin = time.monotonic()
            if tron:
                save_map(node)
            else:
                writer.save()
            save_s = time.monotonic() - begin
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=60)
        stats = resource.getrusage(resource.RUSAGE_CHILDREN)
        result = {"variant": variant, "trial": trial, "save_s": save_s, "clouds": clouds,
                  "sampled_frames": writer.frames, "sampled_points": writer.count,
                  "capture_cpu_s": capture_cpu * 1e-9, "mapper_peak_kib": stats.ru_maxrss,
                  "exit": proc.returncode, "playback": "step" if step else "realtime"}
        (folder / "run.json").write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result), flush=True)


def main():
    """Create the input cache or replay it once with the currently sourced overlay."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("prepare", "reference", "run"))
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--trial", type=int, choices=(1, 2, 3), default=1)
    parser.add_argument("--seed", type=int, help="Override the sensor acquisition seed for prepare.")
    parser.add_argument("--trace", type=Path, help="Path to the compiled stairwell_trace.so.")
    args = parser.parse_args()
    if args.stage == "run" and not (args.trace and args.trace.is_file()):
        parser.error("Supply the compiled ROS observer with --trace.")
    rclpy.init(args=[])
    try:
        if args.stage == "prepare":
            prepare(args.output_dir.resolve(), args.seed)
        elif args.stage == "reference":
            clean_map(args.output_dir.resolve())
        else:
            run(args.output_dir.resolve(), args.trial, args.trace.resolve())
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
