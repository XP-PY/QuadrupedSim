#!/usr/bin/env python3
"""Serve a local phone dashboard for robot mapping and read-only motor capture."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import fcntl
from functools import partial
import json
import math
import os
import re
import secrets
import signal
import subprocess
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from ipaddress import IPv4Address
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from d1_max_slam.algorithms.fast_lio.profile import matching_overlay, use_tron2
import numpy as np
import rclpy
import yaml
from mapping_session import (CONFIG, FAST, KISS, check_export, prepare_run, preview_points,
                             preview_pose, read_config, select_algorithms, write_pair_manifest)
from motor_capture import MotorCapture
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from registered_map import RegisteredMap
from sensor_msgs.msg import PointCloud2

WEB = Path("src/d1_max_slam/web")


def load_proxy_access(workspace):
    """Read an optional hotspot shortcut from a private file on the robot.

    Args:
        workspace: Board-local SLAM workspace, or None for a standalone server.

    Returns:
        The trusted proxy IPv4 address and its authorization header, or None.

    Raises:
        TypeError: The configuration does not specify a proxy address string.
        ValueError: The file is not private or contains invalid settings.
    """
    if not workspace:
        return None
    path = Path(workspace) / "web_access.yaml"
    if not path.exists():
        return None
    if not path.is_file() or path.stat().st_mode & 0o077:
        raise ValueError("Restrict web_access.yaml to the current user (chmod 600).")
    settings = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(settings, dict) or not isinstance(settings.get("proxy_ipv4"), str):
        raise TypeError("Set proxy_ipv4 in web_access.yaml to the hotspot proxy address.")
    proxy = IPv4Address(settings["proxy_ipv4"])
    code = settings.get("code")
    if not isinstance(code, str) or not re.fullmatch(r"[a-zA-Z0-9_-]{4,64}", code):
        raise ValueError("Set code to 4-64 URL-safe letters, digits, underscores or hyphens.")
    return str(proxy), ("Bearer " + code).encode()


class Mapper:
    """Track one owned ROS launch process, its live preview and its export."""

    def __init__(self, algorithm, directory, lidar):
        """Write the exact profile and allocate independent preview state."""
        self.algorithm = algorithm
        self.directory = directory
        self.parameters, self.body_from_imu = prepare_run(directory, algorithm, lidar)
        self.tron2 = algorithm == FAST and use_tron2()
        self.saved_maps = {}
        self.settings = read_config(self.parameters)["/**"]["ros__parameters"] if self.tron2 else None
        # LimX has already levelled the map. The IMU mounting still affects yaw.
        levelled = self.tron2 and self.settings["mapping"]["gravity_align_world"]
        self.axes = np.eye(3) if levelled else self.body_from_imu
        self.registered = (RegisteredMap(directory, self.axes, preview_only=self.tron2)
                           if algorithm == FAST else None)
        self.phase = "starting"
        self.proc = None
        self.points = b""
        self.version = 0
        self.path = []
        self.distance = 0.0
        self.heading = 0.0
        self.samples = 0
        self.saved_samples = None
        self.trajectory = None
        self.trajectory_incomplete = False

    def launch(self, lock_fd, logs):
        """Start the selected adapter and keep the cross-process session lock alive."""
        command = [
            "ros2", "launch", "d1_max_slam", "experiment.launch.py",
            f"experiment_config:={self.directory / 'experiment.yaml'}",
            f"algorithm_config:={self.parameters}", f"slam_output:={self.directory}",
            "dashboard_topics:=true",
        ]
        if self.algorithm == FAST:
            # FAST-LIO has no TUM export. Keep every delivered pose in its native
            # IMU frame, independent of the decimated display path and browser.
            self.trajectory = (self.directory / "odometry.tum").open("x", buffering=1, encoding="ascii")
        log = logs / f"{self.directory.parent.name}_{self.directory.name}.log"
        with log.open("ab") as output:
            self.proc = subprocess.Popen(
                command, start_new_session=True, pass_fds=(lock_fd,), stdin=subprocess.DEVNULL,
                stdout=output, stderr=subprocess.STDOUT, env={**os.environ, "ROS_LOG_DIR": str(logs)},
            )

    def odometry(self, message):
        """Append a raw IMU pose and update a compact, forward-facing browser trail."""
        p, q = message.pose.pose.position, message.pose.pose.orientation
        position, quaternion = [p.x, p.y, p.z], [q.x, q.y, q.z, q.w]
        if not all(map(math.isfinite, position + quaternion)) or not any(quaternion):
            return
        if self.trajectory:
            stamp = message.header.stamp
            values = " ".join(f"{v:.12g}" for v in position + quaternion)
            try:
                self.trajectory.write(f"{stamp.sec}.{stamp.nanosec:09d} {values}\n")
            except OSError as error:
                if not self.trajectory_incomplete:
                    print(f"Cannot write {self.algorithm} trajectory: {error}")
                # Keep the map available for export after a disk write failure.
                self.trajectory_incomplete = True
        self.samples += 1
        xyz, self.heading = preview_pose(position, quaternion, self.axes, self.body_from_imu)
        if not self.path or math.dist(xyz, self.path[-1]) > 0.08:
            if self.path:
                self.distance += math.dist(xyz, self.path[-1])
            self.path.append(xyz)
            if len(self.path) > 1500:
                self.path = self.path[::2]
        self.update_ready()

    def update_ready(self):
        """Wait for odometry even if the first scan arrived before its pose."""
        if not self.samples:
            return
        if self.registered and self.registered.pending is not None:
            self.phase = "save_error"
        elif self.phase == "starting" and (self.algorithm == KISS or self.points):
            self.phase = "running"

    def export(self):
        """Save through the selected mapper and verify all outputs before shutdown."""
        if self.registered and not self.tron2:
            self.registered.save()
        else:
            result = subprocess.run(
                ["ros2", "service", "call", f"/{self.algorithm}/save_map", "std_srvs/srv/Trigger", "{}"],
                text=True, capture_output=True, timeout=180, check=False,
            )
            print(result.stdout, result.stderr)
            if result.returncode or "success=True" not in result.stdout:
                raise RuntimeError(f"{self.algorithm} save was not confirmed.")
        counts = check_export(self.directory, self.algorithm, dual_map=self.tron2)
        if self.tron2:
            write_pair_manifest(self.directory, self.settings)
            self.saved_maps = counts

    def stop(self):
        """Stop only the foreground launcher. It forwards SIGINT to its own nodes."""
        if self.proc is not None and self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            self.proc.wait(timeout=20)

    def close(self):
        """Close the trajectory and count the samples in the final snapshot."""
        if self.trajectory:
            try:
                self.trajectory.close()
            except OSError as error:
                print(f"Cannot close {self.algorithm} trajectory: {error}")
                self.trajectory_incomplete = True
            self.trajectory = None
        if self.phase == "cancelled" and self.registered:
            self.registered.discard()
            self.points = b""
            self.version += 1
        if self.phase == "saved":
            # KISS can publish more poses while the frozen snapshot is being written.
            try:
                with (self.directory / "odometry.tum").open("rb") as trajectory:
                    self.saved_samples = sum(1 for _ in trajectory)
            except OSError as error:
                print(f"Cannot count {self.algorithm} saved poses: {error}")
                self.trajectory_incomplete = True

    def status(self):
        """Return a preview snapshot without transferring the map itself."""
        return {"phase": self.phase, "version": self.version, "count": len(self.points) // 12,
                "tron2": self.tron2, "saved_maps": self.saved_maps,
                "map_scans": self.registered.frames if self.registered else None,
                "map_points": self.registered.count if self.registered else None,
                "samples": self.samples, "saved_samples": self.saved_samples,
                "path": self.path.copy(), "heading": self.heading,
                "distance": round(self.distance, 2), "trajectory_incomplete": self.trajectory_incomplete}


class Mapping:
    """Own a single robot mapping session with one or two independent estimators."""

    def __init__(self, node):
        """Receive KISS snapshots and independent FAST-LIO registered scans."""
        self.node = node
        self.lock = threading.RLock()
        self.worker = self.guard = self.directory = None
        self.runs = {}
        self.algorithm = KISS
        self.default_lidar = read_config(CONFIG / "experiments/kiss_slam_robot.yaml")["lidar"]
        self.lidar = self.default_lidar
        self.root = Path(os.environ.get("D1_SLAM_DATA", Path(os.environ["SHARED_ROOT"]) / "d1_max_slam"))
        self.workspace = Path(os.environ["D1_SLAM_WS"])
        self.fast_available = self.fast_installed()
        for name in (KISS, FAST):
            node.create_subscription(Odometry, f"/{name}/odometry", partial(self.odometry, name), 100)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(PointCloud2, "/kiss_slam/map", partial(self.preview, KISS), qos)
        node.create_subscription(PointCloud2, "/fast_lio/cloud_registered", partial(self.preview, FAST),
                                 qos_profile_sensor_data)

    @staticmethod
    def fast_installed():
        """Check both optional executables without importing the FAST-LIO driver."""
        try:
            if not matching_overlay(get_package_prefix("fast_lio")):
                return False
            return all(os.access(Path(get_package_prefix(package)) / "lib" / package / exe, os.X_OK)
                       for package, exe in (("fast_lio", "fastlio_mapping"), ("d1_max_slam", "fast_lio_input")))
        except PackageNotFoundError:
            return False

    def _receiver(self, name):
        """Select a live mapper under the lock, freezing both FAST-LIO streams at stop."""
        run = self.runs.get(name)
        if not self.guard or not run:
            return None
        if run.phase in ("starting", "running") or (name == KISS and run.phase in ("saving", "save_error")):
            return run
        return None

    def odometry(self, name, message):
        """Append the pose only while the corresponding session accepts data."""
        with self.lock:
            run = self._receiver(name)
            if run:
                run.odometry(message)

    def preview(self, name, message):
        """Accumulate selected FAST-LIO scans or sample a complete KISS preview."""
        with self.lock:
            run = self._receiver(name)
            if not run:
                return
            try:
                points = run.registered.capture(message) if run.registered else preview_points(message, run.axes)
            except OSError as error:
                print(f"Cannot append FAST-LIO scan: {error}")
                run.update_ready()
                return
            except (ValueError, TypeError) as error:
                self.node.get_logger().warning(f"Skipping {name} point cloud: {error}", throttle_duration_sec=5.0)
                return
            if points:
                run.points = points
                run.version += 1
                run.update_ready()

    def cloud(self, name):
        """Return the selected preview, defaulting to the first active estimator."""
        with self.lock:
            run = self.runs.get(name) if name else next(iter(self.runs.values()), None)
            return run.points if run else b""

    def start(self, lidar, algorithm=KISS):
        """Validate a complete selection and launch both readers under one robot lock."""
        names = select_algorithms(algorithm, lidar)
        with self.lock:
            self._reap()
            topics = [f"/{name}/odometry" for name in names]
            if FAST in names:
                topics.append("/fast_lio/cloud_registered")
            if self.guard or any(self.node.count_publishers(topic) for topic in topics):
                raise ValueError("Mapping is already active.")
            if FAST in names and not self.fast_available:
                raise ValueError("FAST-LIO is not installed on this robot.")
            guard = (self.workspace / "robot_mapping.lock").open("a")
            runs = {}
            try:
                try:
                    fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError as error:
                    raise ValueError("Mapping is already active.") from error
                maps, logs = self.root / "maps", self.root / "logs"
                maps.mkdir(parents=True, exist_ok=True)
                logs.mkdir(parents=True, exist_ok=True)
                directory = Path(tempfile.mkdtemp(prefix=time.strftime("%Y%m%d_%H%M%S_"), dir=maps))
                runs = {name: Mapper(name, directory / name if len(names) > 1 else directory, lidar)
                        for name in names}
                for run in runs.values():
                    run.launch(guard.fileno(), logs)
            except Exception:
                guard.close()
                for run in runs.values():
                    try:
                        run.stop()
                    finally:
                        run.close()
                raise
            self.guard, self.directory, self.runs = guard, directory, runs
            self.algorithm, self.lidar = algorithm, lidar

    def _reap(self):
        """Mark early exits and release the session lock once all children have exited."""
        if not self.guard:
            return
        for run in self.runs.values():
            if run.phase not in ("saving", "cancelling", "saved", "cancelled", "error") and run.proc.poll() is not None:
                run.phase = "error"
                run.close()
        if all(run.phase in ("saved", "cancelled", "error") for run in self.runs.values()):
            self.guard.close()
            self.guard = None

    def _phase(self):
        """Summarize partial readiness and distinguish partial exports from success."""
        states = {run.phase for run in self.runs.values()}
        for phase in ("saving", "cancelling", "save_error", "running", "starting"):
            if phase in states:
                return phase
        if "saved" in states:
            return "saved" if len(states) == 1 else "partial"
        return "error" if "error" in states else "idle"

    def finish(self, cancel=False):
        """Export each ready mapper once, or cancel only while no mapper is ready."""
        with self.lock:
            self._reap()
            phase = self._phase()
            if cancel and phase != "starting":
                raise ValueError("Mapping is no longer waiting for the first pose.")
            if not cancel and phase not in ("running", "save_error"):
                raise ValueError("Mapping is not ready to save.")
            targets = []
            for run in self.runs.values():
                if run.phase in ("starting", "running", "save_error"):
                    run.phase = "cancelling" if run.phase == "starting" else "saving"
                    targets.append(run)
            self.worker = threading.Thread(target=self._finish_all, args=(targets,), name="save-mapping")
            self.worker.start()

    def _finish_all(self, targets):
        """Request exports concurrently so one slow service cannot delay the other."""
        with ThreadPoolExecutor(max_workers=len(targets)) as pool:
            list(pool.map(self._finish_one, targets))

    def _finish_one(self, run):
        """Keep a failed mapper alive for retry without exporting its sibling twice."""
        saving = run.phase == "saving"
        try:
            if saving:
                run.export()
            run.stop()
            outcome = "saved" if saving else "cancelled"
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
            print(f"{run.algorithm} export failed: {error}")
            outcome = "save_error" if run.proc.poll() is None else "error"
        with self.lock:
            run.phase = outcome
            if run.registered and outcome == "saved":
                run.points = run.registered.preview.tobytes()
                run.version += 1
            if outcome != "save_error":
                run.close()
            self._reap()

    def status(self):
        """Publish one consistent session and separate preview metadata per algorithm."""
        with self.lock:
            self._reap()
            return {"phase": self._phase(), "directory": self.directory.name if self.directory else None,
                    "algorithm": self.algorithm, "lidar": self.lidar, "fast_available": self.fast_available,
                    "fast_variant": "TRON2" if use_tron2() else "HKU",
                    "outputs": {name: run.status() for name, run in self.runs.items()}}

    def recording_context(self):
        """Identify the map associated with the start of an independent sensor recording."""
        with self.lock:
            self._reap()
            if self.guard:
                return {"directory": self.directory.name, "algorithm": self.algorithm, "lidar": self.lidar}
            return None

    def close(self):
        """Flush active sessions and release failed jobs when the server exits."""
        with self.lock:
            self._reap()
            phase = self._phase()
            if phase in ("running", "starting", "save_error"):
                self.finish(cancel=phase == "starting")
        if self.worker:
            self.worker.join()
        # A failed export normally stays live for a retry. Once the HTTP server
        # has shut down there is no client left to control that process.
        for run in self.runs.values():
            if run.phase == "save_error":
                try:
                    run.stop()
                except (OSError, subprocess.TimeoutExpired) as error:
                    print(f"Cannot stop {run.algorithm} on shutdown: {error}")
                run.close()
                run.phase = "error"
        self._reap()


class Handler(BaseHTTPRequestHandler):
    """Serve a fixed asset list and authenticated operations on this robot only."""

    def log_message(self, *_args):
        """Avoid logging phone addresses and individual status polls."""

    def send_body(self, body, kind="application/json", code=200):
        """Send uncached content with same-origin browser restrictions."""
        if kind == "application/json":
            body = json.dumps(body, allow_nan=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Security-Policy", "default-src 'self'; frame-ancestors 'none'; base-uri 'none'")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(body)

    def authorized(self):
        """Accept the session token everywhere and the shortcut only via the configured proxy."""
        supplied = self.headers.get("Authorization", "").encode()
        if secrets.compare_digest(supplied, ("Bearer " + self.server.token).encode()):
            return True
        # Use the TCP peer, never a client-provided Host or forwarded address.
        shortcut = self.server.proxy_access
        if shortcut and self.client_address[0] == shortcut[0] and secrets.compare_digest(supplied, shortcut[1]):
            return True
        self.send_body({"error": "Open the session link printed on the robot."}, code=401)
        return False

    def do_GET(self):
        """Serve the phone UI, current job states or a packed float32 preview."""
        assets = {"/": ("index.html", "text/html; charset=utf-8"), "/style.css": ("style.css", "text/css"),
                  "/panel.js": ("panel.js", "text/javascript; charset=utf-8")}
        if self.path in assets:
            name, kind = assets[self.path]
            self.send_body((WEB / name).read_bytes(), kind)
        elif self.authorized():
            if self.path == "/status":
                self.send_body({"motor": self.server.motor.status(), "map": self.server.mapping.status()})
            elif self.path in ("/cloud", "/cloud/kiss_slam", "/cloud/fast_lio"):
                self.send_body(self.server.mapping.cloud(self.path[7:]), "application/octet-stream")
            else:
                self.send_error(404)

    def do_POST(self):
        """Dispatch a bounded JSON request without accepting arbitrary commands or paths."""
        if not self.authorized():
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 8192 or self.headers.get_content_type() != "application/json":
                raise ValueError("Expected a small JSON request.")
            form = json.loads(self.rfile.read(size))
            if not isinstance(form, dict):
                raise TypeError("Expected a JSON object.")
            motor, mapping = self.server.motor, self.server.mapping
            if self.path == "/motor/start":
                motor.start(form, mapping.recording_context())
            elif self.path == "/motor/mark":
                motor.mark(form)
            elif self.path == "/motor/stop":
                motor.stop()
            elif self.path == "/map/start":
                mode = form.get("algorithm", KISS)
                mapping.start(form.get("lidar", mapping.default_lidar if mode == KISS else "front"), mode)
            elif self.path == "/map/cancel":
                mapping.finish(cancel=True)
            elif self.path == "/map/finish":
                mapping.finish()
            else:
                self.send_error(404)
                return
        except (ValueError, TypeError, OSError, RuntimeError) as error:
            self.send_body({"error": str(error)}, code=409)
            return
        self.send_body({"ok": True})


def main():
    """Run the dashboard until interrupted, closing owned children before ROS shutdown."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="127.0.0.1", help="Onboard address accessible on the trusted local network.")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--reference-topic", action="append", default=[], help="Additional observed reference topic.")
    args = parser.parse_args()
    if any(not t.startswith("/") or t.startswith("//") for t in args.reference_topic):
        parser.error("Reference topics must be absolute ROS topic names.")
    try:
        proxy_access = load_proxy_access(os.environ.get("D1_SLAM_WS"))
    except yaml.YAMLError:
        parser.error("Invalid YAML in web_access.yaml.")
    except (OSError, TypeError, ValueError) as error:
        parser.error(f"Cannot load dashboard proxy settings: {error}")
    data = Path(os.environ.get("D1_MOTOR_DATA", Path(os.environ["SHARED_ROOT"]) / "d1_max_motor_capture"))
    stop = threading.Event()

    def request_stop(_signum, _frame):
        """Request a graceful stop without interrupting a pending rosbag write."""
        stop.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("d1_mapping_dashboard", start_parameter_services=False)
    with ThreadingHTTPServer((args.bind, args.port), Handler) as server:
        server.token = secrets.token_urlsafe(24)
        server.proxy_access = proxy_access
        server.motor = MotorCapture(node, data, args.reference_topic)
        server.mapping = Mapping(node)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        print(f"Open http://{args.bind}:{server.server_port}/#{server.token}")
        try:
            while not stop.is_set():
                rclpy.spin_once(node, timeout_sec=0.2)
        finally:
            server.shutdown()
            server.motor.stop("server_exit")
            server.mapping.close()
            if server.motor.worker:
                server.motor.worker.join()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
