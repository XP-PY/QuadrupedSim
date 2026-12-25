"""Run a gripper-only ROS session with a loopback, read-only status page."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import signal
import subprocess
from threading import Thread
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Joy
import yaml

from .gripper import GripperSession

TOPIC = "/nova5_teleop/joy"
URL = "http://127.0.0.1:8021/"


class StatusHandler(BaseHTTPRequestHandler):
    """Expose two fixed resources with no control endpoint or filesystem routing."""

    def log_message(self, format, *args):
        """Keep periodic browser polls out of the controller log."""

    def do_GET(self):
        """Hide stale samples when the control loop is blocked or disconnected."""
        if self.path == "/":
            mime, body = "text/html", self.server.page
        elif self.path == "/api/status":
            stamp, body = self.server.status
            if time.monotonic() - stamp > .3:
                body = b'{"state":"stale"}'
            mime = "application/json"
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


class GripperNode(Node):
    """Poll the gripper and process Xbox gestures in a single serial owner thread."""

    def __init__(self, config, port, direction, speed, mode):
        """Read settings and subscribe only to the local Xbox driver."""
        super().__init__("nova5_gripper_test")
        settings = yaml.safe_load(config.read_text(encoding="utf-8"))
        self.session = GripperSession(settings, port, direction, speed=speed, mode=mode)
        self.create_subscription(Joy, TOPIC, self.joy, 1)

    def joy(self, msg):
        """Keep only fresh, single-source messages and discard delayed samples."""
        stamp = msg.header.stamp
        age = (time.time_ns() - stamp.sec * 10**9 - stamp.nanosec) / 1e9
        single = self.count_publishers(TOPIC) == 1
        self.session.receive(msg.axes, msg.buttons, time.monotonic()-age, single)

    def stop(self, signum, stack):
        """Request loop termination and let the serial owner stop any active movement."""
        self.session.stopping = True

    def run(self, server):
        """Publish snapshots and event transitions independently of the browser."""
        last = None
        while rclpy.ok() and not self.session.stopping:
            rclpy.spin_once(self, timeout_sec=.01)
            self.session.observe()
            status = self.session.snapshot()
            server.status = time.monotonic(), json.dumps(status).encode()
            key = (status["state"], status["fault"], status["events"][:1])
            if key != last:
                self.get_logger().info(f"Gripper state={key[0]} fault={key[1] or '-'} latest={key[2]}")
                last = key


def main():
    """Serve local telemetry and allow only operator-initiated gripper transactions."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("page", type=Path)
    parser.add_argument("port")
    parser.add_argument("direction", choices=("observe", "min", "max"))
    parser.add_argument("--motion", choices=("hold", "once"), default="hold")
    parser.add_argument("--speed", choices=(10, 50), type=int, default=10)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    with ThreadingHTTPServer(("127.0.0.1", 8021), StatusHandler) as server:
        server.page = args.page.read_bytes()
        server.status = 0., b"{}"
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = GripperNode(args.config, args.port, args.direction, args.speed, args.motion)
        signal.signal(signal.SIGINT, node.stop)
        signal.signal(signal.SIGTERM, node.stop)
        Thread(target=server.serve_forever, daemon=True).start()
        try:
            node.get_logger().info(f"Gripper test at {URL}, motion={args.motion} (Xbox only, no arm commands).")
            if not args.no_browser:
                subprocess.Popen(["xdg-open", URL], start_new_session=True,
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            node.run(server)
        finally:
            node.session.stopping = True
            node.session.close()
            server.shutdown()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
