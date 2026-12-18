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

from .feedback import read_feedback
from .gripper import GripperSession, inhibit
from .guard import FEEDBACK_TIMEOUT
from .sdk import official_sdk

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
    """Sample the controller independently while the operator selects presets."""

    def __init__(self, config, address):
        """Read settings and subscribe only to the local Xbox driver."""
        super().__init__("nova5_gripper_test")
        self.address = address
        self.session = GripperSession(yaml.safe_load(config.read_text(encoding="utf-8")), address)
        self.sample = None
        self.create_subscription(Joy, TOPIC, self.joy, 1)

    def joy(self, msg):
        """Keep only fresh, single-source messages and discard delayed samples."""
        stamp = msg.header.stamp
        age = (time.time_ns() - stamp.sec * 10**9 - stamp.nanosec) / 1e9
        single = self.count_publishers(TOPIC) == 1
        self.session.receive(msg.axes, msg.buttons, time.monotonic()-age, self.sample, single)

    def reader(self):
        """Invalidate authorization on gaps, including during blocking V4 replies."""
        epoch = 0
        while not self.session.stopping:
            last = 0.
            try:
                for frame in read_feedback(self.address):
                    if self.session.stopping:
                        return
                    now = time.monotonic()
                    if now - last >= FEEDBACK_TIMEOUT or inhibit(frame):
                        epoch += 1
                    last = now
                    self.sample = epoch, now, frame
            except (OSError, ValueError) as error:
                self.sample = None
                if not self.session.stopping:
                    self.get_logger().warning(f"Feedback unavailable: {error}", throttle_duration_sec=5.)
                    time.sleep(.5)

    def stop(self, signum, stack):
        """End the session without changing either physical output."""
        self.session.stopping = True

    def run(self, server):
        """Publish snapshots and event transitions independently of the browser."""
        Thread(target=self.reader, daemon=True).start()
        last = None
        while rclpy.ok() and not self.session.stopping:
            rclpy.spin_once(self, timeout_sec=.01)
            self.session.observe(self.sample)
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
    parser.add_argument("address")
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    official_sdk()
    with ThreadingHTTPServer(("127.0.0.1", 8021), StatusHandler) as server:
        server.page = args.page.read_bytes()
        server.status = 0., b"{}"
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = GripperNode(args.config, args.address)
        signal.signal(signal.SIGINT, node.stop)
        signal.signal(signal.SIGTERM, node.stop)
        Thread(target=server.serve_forever, daemon=True).start()
        try:
            node.get_logger().info(f"Gripper test at {URL} (Xbox only, no arm commands).")
            if not args.no_browser:
                subprocess.Popen(["xdg-open", URL], start_new_session=True,
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            node.run(server)
        finally:
            node.session.stopping = True
            node.session.disconnect()
            server.shutdown()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
