#!/usr/bin/env python3
"""Serve a local phone dashboard for KISS mapping and read-only motor capture."""

import argparse
import json
import math
import os
import re
import secrets
import signal
import subprocess
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from ipaddress import IPv4Address
from pathlib import Path

import numpy as np
import rclpy
import yaml
from motor_capture import MotorCapture
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2

WEB = Path("src/d1_max_slam/web")
MAPPER = "scripts/d1_max_slam/robot_mapping.sh"
PROFILE = Path("src/d1_max_slam/config/experiments/kiss_slam_robot.yaml")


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


class Mapping:
    """Control only the dashboard's own foreground mapping child and retain its last preview."""

    def __init__(self, node):
        """Subscribe to the project odometry and transient preview cloud."""
        self.lock = threading.RLock()
        self.phase = "idle"
        self.proc = None
        self.worker = None
        self.directory = None
        self.points = b""
        self.version = 0
        self.path = []
        self.distance = 0
        self.heading = 0
        self.default_lidar = yaml.safe_load(PROFILE.read_text(encoding="utf-8"))["lidar"]
        self.lidar = self.default_lidar
        self.node = node
        node.create_subscription(Odometry, "/kiss_slam/odometry", self.odometry, 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(PointCloud2, "/kiss_slam/map", self.preview, qos)

    def odometry(self, message):
        """Record a display trail without changing the stored high-rate trajectory."""
        with self.lock:
            if self.phase not in ("starting", "running", "saving", "save_error"):
                return
            if self.phase == "starting":
                self.phase = "running"
            p = message.pose.pose.position
            q = message.pose.pose.orientation
            xyz = [p.x, p.y, p.z]
            self.heading = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            if not self.path or math.dist(xyz, self.path[-1]) > 0.08:
                if self.path:
                    self.distance += math.dist(xyz, self.path[-1])
                self.path.append(xyz)
                if len(self.path) > 1500:
                    self.path = self.path[::2]

    def preview(self, message):
        """Bound browser traffic by sampling the packed XYZ preview only."""
        if message.point_step != 12 or message.height != 1 or message.is_bigendian:
            return
        cloud = np.frombuffer(message.data, dtype="<f4").reshape(-1, 3)
        with self.lock:
            self.points = cloud[::max(1, math.ceil(len(cloud) / 100000))].tobytes()
            self.version += 1

    def start(self, lidar):
        """Launch one session with the selected sensors and the shared indoor settings."""
        if lidar not in ("front", "dual"):
            raise ValueError("Select front or dual LiDAR for mapping.")
        with self.lock:
            if self.proc is not None or self.node.count_publishers("/kiss_slam/odometry"):
                raise ValueError("Mapping is already active.")
            # Noninteractive ros2 launch forwards SIGINT to its own nodes. Signal only
            # the launcher so a second interrupt cannot break node cleanup.
            self.proc = subprocess.Popen([MAPPER, "start", lidar], stdin=subprocess.DEVNULL,
                                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                         text=True, start_new_session=True)
            self.lidar = lidar
            self.path = []
            self.points = b""
            self.version += 1
            self.directory = None
            self.distance = 0
            self.heading = 0
            self.phase = "starting"
            threading.Thread(target=self.read_log, args=(self.proc,), daemon=True).start()

    def read_log(self, proc):
        """Track the output path and surface unexpected termination in the dashboard."""
        for line in proc.stdout:
            print(line.rstrip())
            if line.startswith("Map directory: "):
                with self.lock:
                    self.directory = Path(line.strip()).name
        proc.wait()
        with self.lock:
            if self.proc is proc and self.phase != "saving":
                self.phase = "idle" if self.phase == "cancelling" else "error"
                self.proc = None

    def cancel(self):
        """Allow a different input if a missing scanner prevents the first pose."""
        with self.lock:
            if self.phase != "starting":
                raise ValueError("Mapping is no longer waiting for the first pose.")
            self.proc.send_signal(signal.SIGINT)
            self.phase = "cancelling"

    def finish(self):
        """Save before shutdown and allow retries if the save service fails."""
        with self.lock:
            if self.phase not in ("running", "save_error"):
                raise ValueError("Mapping has not received a scan yet.")
            self.phase = "saving"
            self.worker = threading.Thread(target=self.save, name="save-mapping")
            self.worker.start()

    def save(self):
        """Ask the launcher to stop its nodes only after a confirmed successful export."""
        proc = self.proc
        try:
            result = subprocess.run([MAPPER, "save"], text=True, capture_output=True, timeout=180, check=False)
            print(result.stdout, result.stderr)
            if result.returncode or "success=True" not in result.stdout:
                raise RuntimeError("Save was not confirmed.")
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            proc.wait(timeout=20)
            with self.lock:
                self.phase = "saved"
                self.proc = None
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
            print(f"Map export failed: {error}")
            with self.lock:
                self.phase = "save_error" if proc.poll() is None else "error"
                if self.phase == "error":
                    self.proc = None

    def status(self):
        """Return a consistent display snapshot with a cache key for the point cloud."""
        with self.lock:
            return {"phase": self.phase, "directory": self.directory, "lidar": self.lidar,
                    "version": self.version, "count": len(self.points) // 12,
                    "path": self.path.copy(), "heading": self.heading,
                    "distance": round(self.distance, 2)}

    def close(self):
        """Export an ongoing session at shutdown, leaving a failed export available for recovery."""
        with self.lock:
            if self.phase in ("running", "save_error"):
                self.finish()
            elif self.phase == "starting" and self.proc and self.proc.poll() is None:
                self.cancel()
        if self.worker:
            self.worker.join()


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
            elif self.path == "/cloud":
                self.send_body(self.server.mapping.points, "application/octet-stream")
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
                motor.start(form)
            elif self.path == "/motor/mark":
                motor.mark(form)
            elif self.path == "/motor/stop":
                motor.stop()
            elif self.path == "/map/start":
                mapping.start(form.get("lidar", mapping.default_lidar))
            elif self.path == "/map/cancel":
                mapping.cancel()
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
