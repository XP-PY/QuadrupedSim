#!/usr/bin/env python3
"""Bridge incoming Nova 5 feedback to private ROS topics on the receiving host."""

from collections import deque
from ipaddress import IPv4Address
import signal
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

from dobot_nova5_moveit.teleoperation import JOINTS
from dobot_nova5_moveit.teleoperation.feedback import MODES, read_feedback
from dobot_nova5_moveit.teleoperation.sdk import REVISION, official_sdk


class FeedbackNode(Node):
    """Publish host-stamped joint states, optional TCP poses and connection diagnostics."""

    def __init__(self):
        """Require an explicit controller IP and create only feedback publishers."""
        official_sdk()
        super().__init__("nova5_feedback")
        self.address = str(IPv4Address(self.declare_parameter("robot_ip", "").value))
        self.session_mode = "feedback"
        self.backend = "none"
        self.last_fault = ""
        self.alarm_text = ""
        self.drive_flags = None
        self.joints = self.create_publisher(JointState, "~/joint_states", 1)
        self.poses = self.create_publisher(PoseStamped, "~/tcp_pose", 1)
        self.diagnostics = self.create_publisher(DiagnosticArray, "~/status", 1)
        self.arrivals = deque(maxlen=126)
        self.next_report = 0.
        self.stopping = False

    def request_stop(self, signum, stack):
        """Leave the receive loop before destroying the ROS context."""
        self.stopping = True

    def _report(self, frame=None):
        """Publish mode, frame selection and host reception rate or flag a lost stream."""
        report = DiagnosticArray()
        report.header.stamp = self.get_clock().now().to_msg()
        status = DiagnosticStatus(name="Dobot feedback", hardware_id="Nova 5")
        if frame is None:
            status.message = "Disconnected"
            status.level = DiagnosticStatus.STALE
        else:
            status.message = MODES.get(frame.mode, "Unknown")
            flags = (frame.enabled, frame.error, frame.collision)
            if self.session_mode != "feedback" and self.drive_flags != flags:
                self.drive_flags = flags
                self.get_logger().info(
                    f"Controller feedback: mode={frame.mode} enabled={frame.enabled} "
                    f"error={frame.error} collision={frame.collision}.")
            if frame.mode in (9, 11) or frame.error or frame.collision:
                status.level = DiagnosticStatus.ERROR
            span = self.arrivals[-1] - self.arrivals[0]
            rate = (len(self.arrivals) - 1) / span if span > 0 else 0.
            fields = {"mode": frame.mode, "controller_ms": frame.device_ms,
                      "enabled": int(frame.enabled), "error": int(frame.error),
                      "safety_stops_released": int(frame.safety_stops_released),
                      "session_mode": self.session_mode, "backend": self.backend, "sdk_revision": REVISION,
                      "user": frame.user, "tool": frame.tool, "rate_hz": f"{rate:.1f}",
                      "flange_reference": int(frame.tcp is not None)}
            if frame.payload:
                fields["payload"] = " ".join(f"{v:g}" for v in frame.payload)
            if frame.expected_payload:
                fields["expected_payload"] = " ".join(f"{v:g}" for v in frame.expected_payload)
            if self.last_fault:
                fields["last_fault"] = self.last_fault
            if self.alarm_text and (frame.error or frame.mode == 9):
                fields["alarm"] = self.alarm_text
            status.values = [KeyValue(key=k, value=str(v)) for k, v in fields.items()]
        report.status = [status]
        self.diagnostics.publish(report)

    def _publish(self, frame):
        """Use a single host receipt timestamp for both measurements of the same frame."""
        now = time.monotonic()
        self.arrivals.append(now)
        msg = JointState()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(frame.received_ns, 10**9)
        msg.name = list(JOINTS)
        msg.position = list(frame.position)
        msg.velocity = list(frame.velocity)
        self.joints.publish(msg)
        if frame.tcp is not None:
            pose = PoseStamped()
            pose.header.stamp = msg.header.stamp
            pose.header.frame_id = "base_link"
            p, q = pose.pose.position, pose.pose.orientation
            p.x, p.y, p.z, q.x, q.y, q.z, q.w = frame.tcp
            self.poses.publish(pose)
        if now >= self.next_report:
            self._report(frame)
            self.next_report = now + 0.1

    def run(self):
        """Reconnect after stream errors without extrapolating or replaying old data."""
        while not self.stopping and rclpy.ok():
            self.arrivals.clear()
            self.next_report = 0.
            try:
                for frame in read_feedback(self.address):
                    if self.stopping or not rclpy.ok():
                        return
                    if not self.arrivals:
                        self.get_logger().info("Receiving Nova 5 feedback (read only).")
                    self._publish(frame)
                    rclpy.spin_once(self, timeout_sec=0.)
            except (OSError, ValueError) as error:
                if self.stopping or not rclpy.ok():
                    return
                self._report()
                self.get_logger().warning(f"Feedback unavailable: {error}", throttle_duration_sec=5.)
                time.sleep(1.)


def main():
    """Run the read-only ROS bridge until the launcher exits."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = FeedbackNode()
    signal.signal(signal.SIGINT, node.request_stop)
    signal.signal(signal.SIGTERM, node.request_stop)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
