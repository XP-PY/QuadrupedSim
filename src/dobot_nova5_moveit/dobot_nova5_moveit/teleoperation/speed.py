"""Publish applied speed limits and accept short-lived requests from the viewer."""

import math
import time

from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from rclpy.duration import Duration
from rclpy.qos import QoSProfile
from std_msgs.msg import UInt8

REQUEST_TOPIC = "/nova5_teleop/set_speed"
STATUS_TOPIC = "/nova5_teleop/speed"
IDLE_STATES = ("READY", "MENU+A TO ARM")


def request_qos():
    """Expire unprocessed slider requests during a slow dashboard transaction."""
    return QoSProfile(depth=1, lifespan=Duration(nanoseconds=100_000_000))


class SpeedControl:
    """Keep speed selection in the controller and report its effective limits."""

    def __init__(self, node, pad):
        """Attach the speed channel to a single motion controller."""
        self.node = node
        self.pad = pad
        self.idle = False
        self.reference = None
        self.status = node.create_publisher(DiagnosticStatus, STATUS_TOPIC, 1)
        node.create_subscription(UInt8, REQUEST_TOPIC, self._request, request_qos())

    def _request(self, message):
        """Reject ambiguous input sources and let the pad check release and freshness."""
        if self.idle and self.node.count_publishers(REQUEST_TOPIC) == 1:
            self.pad.set_speed(message.data, time.monotonic())

    def report(self, state):
        """Report confirmed axes, limits and a display-only gripper intent."""
        self.idle = state in IDLE_STATES
        if self.reference != self.pad.reference:
            self.reference = self.pad.reference
            self.node.get_logger().info(f"TCP velocity reference: {self.reference}")
        scale = self.pad.speed_scale
        values = {
            "percent": self.pad.speed_percent,
            "linear_mm_s": 1000 * self.pad.settings["linear_speed_m_s"] * scale,
            "angular_deg_s": math.degrees(self.pad.settings["angular_speed_rad_s"]) * scale,
            "precision": int(self.pad.precision),
            "adjustable": int(self.idle and self.pad.can_adjust_speed(time.monotonic())),
            "reference": self.reference,
            "gripper_intent": self.pad.gripper_intent,
        }
        self.status.publish(DiagnosticStatus(
            name="Teleoperation speed limits",
            values=[KeyValue(key=key, value=str(value)) for key, value in values.items()]))
