"""Bounded single-axis changes to complete, externally supplied JointCommand frames."""

from copy import deepcopy
import math
from time import monotonic


# Test envelope only. These are not manufacturer safety ratings.
JOG_LIMITS = {"position": 0.02, "velocity": 0.5, "min_time": 0.1, "max_time": 0.5}


def sensor_status_clear(sensor):
    """Require 16 enabled axes with no reported fault bits or diagnostic text."""
    # ZSM-1 JointSensor packs (error_code << 1) | enabled into each byte.
    return (sensor is not None and len(sensor.error) == len(sensor.error_msg) == 16
            and all(code == 1 for code in sensor.error)
            and all(message == "" for message in sensor.error_msg))


def jog_field(name):
    """Choose the command component in hardware coordinates for a named D1 axis."""
    return "velocity" if name.endswith("4_foot") else "position"


def validate_jog(names, name, delta, duration):
    """Reject unknown axes, zero steps, non-finite values and oversized pulses."""
    if (name not in names or type(delta) not in (int, float) or type(duration) not in (int, float)
            or not 0 < abs(delta) <= JOG_LIMITS[jog_field(name)]
            or not JOG_LIMITS["min_time"] <= duration <= JOG_LIMITS["max_time"]):
        raise ValueError("Invalid single-axis pulse.")


def jog_delta(peak, elapsed, duration):
    """Ramp to a signed peak halfway through the pulse and return smoothly to zero."""
    if elapsed <= 0 or elapsed >= duration:
        return 0.0
    return peak * math.sin(math.pi * elapsed / duration) ** 2


def valid_reference(msg, names):
    """Require all five fields for exactly the configured hardware axes."""
    if len(msg.name) != 16 or set(msg.name) != set(names):
        return False
    for field in ("position", "velocity", "effort", "kp", "kd"):
        values = getattr(msg, field)
        if len(values) != 16 or not all(math.isfinite(x) for x in values):
            return False
    return min(msg.kp) >= 0 and min(msg.kd) >= 0


class JointDrive:
    """Overlay one finite pulse on an explicitly configured ROS 2 reference stream.

    The receiving bridge must expire missing commands and independently implement
    the robot's control heartbeat and return to its normal reference. This class
    never selects a shared-memory channel or invents targets for unselected axes.
    """

    def __init__(self, node, names, reference, output, confirmation):
        """Connect to a configured reference and command pair without sending data."""
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from robot_common_interface.msg import JointCommand

        self.node, self.names = node, tuple(names)
        self.reference, self.output = reference, output
        self.confirmation = confirmation
        self.sample = self.pending = self.active = None
        self.received = self.started = 0.0
        self.last_stamp = self.sent_stamp = -1
        self.phase, self.reason = "idle", "reference"
        self.attempt = self.name = None
        self.count = 0
        self.stop_requested = False
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub = node.create_subscription(JointCommand, reference, self._receive, qos)
        self.pub = node.create_publisher(JointCommand, output, 1)

    def _receive(self, msg):
        """Drop invalid frames instead of reusing any part of an earlier command."""
        source_time = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if source_time <= self.last_stamp or not valid_reference(msg, self.names):
            self.sample = None
            return
        self.last_stamp = source_time
        self.received = monotonic()
        self.sample = msg

    def receive(self, words):
        """Queue a confirmed pulse or stop only the operation with a matching ID."""
        if len(words) == 2 and words[0] == "jog_stop":
            if self.pending and self.pending[0] == words[1]:
                self.pending = None
                self.confirmation.clear()
                self.phase, self.attempt = "stopped", words[1]
            elif self.active and words[1] == self.attempt:
                self.stop_requested = True
        elif len(words) == 6 and words[0] == "jog" and not self.active and not self.pending:
            self.pending = words[1:]

    def _block(self, control, owner, enabled, state, healthy):
        """Check ownership, current feedback, reference and receiver before each write."""
        if (not control.busy or control.phase != "accepted" or control.cancel_reason
                or not control.granted or control.lost or owner != control.name):
            return "ownership"
        if enabled is not True or control.sdk.pending is not None:
            return "sdk"
        if not healthy or state is None or set(state.name) != set(self.names):
            return "feedback"
        if self.sample is None or monotonic() - self.received > 0.05:
            return "reference"
        state_time = state.header.stamp.sec * 1_000_000_000 + state.header.stamp.nanosec
        if abs(self.last_stamp - state_time) > 50_000_000:
            return "clock"
        if (self.node.count_publishers(self.reference) != 1 or self.pub.get_subscription_count() != 1
                or self.node.count_publishers(self.output) != 1):
            return "endpoints"
        return ""

    def _begin(self, control, ready):
        """Bind this pulse to one ownership attempt and one recent sample."""
        ticket, source_stamp, name, delta, duration = self.pending
        self.pending = None
        self.attempt, self.name, self.count = ticket, name, 0
        self.phase = "blocked"
        same_owner = self.confirmation.context == control.attempt
        if not self.confirmation.consume(ticket, source_stamp) or not ready or not same_owner:
            return
        delta, duration = float(delta), float(duration)
        validate_jog(self.names, name, delta, duration)
        self.active = (delta, duration)
        self.started = monotonic()
        self.stop_requested = False
        self.phase = "running"

    def tick(self, control, owner, enabled, state, healthy, quiet, sensor):
        """Process one new reference at most once, ending on timeout or lost readiness."""
        try:
            self.reason = self._block(control, owner, enabled, state, healthy)
            if not self.reason and not sensor_status_clear(sensor):
                self.reason = "sensor_status"
            if not self.reason and not quiet and not self.active:
                self.reason = "moving"
            if self.pending:
                self._begin(control, not self.reason)
            if self.reason:
                self.confirmation.clear()
                if self.active:
                    self.active, self.phase = None, "interrupted"
                return
            if not self.active or self.sent_stamp == self.last_stamp:
                return
            peak, duration = self.active
            elapsed = monotonic() - self.started
            final = self.stop_requested or elapsed >= duration
            frame = deepcopy(self.sample)
            i = frame.name.index(self.name)
            if not final:
                field = jog_field(self.name)
                values = getattr(frame, field)
                values[i] += jog_delta(peak, elapsed, duration)
            self.pub.publish(frame)
            self.sent_stamp = self.last_stamp
            self.count += 1
            if final:
                self.active = None
                self.phase = "stopped" if self.stop_requested else "finished"
        except (ValueError, RuntimeError, OverflowError) as exc:
            self.confirmation.clear()
            self.pending = self.active = None
            self.phase, self.reason = "interrupted", type(exc).__name__

    def snapshot(self, source_stamp, control):
        """Return driver state without treating publication as a motor acknowledgement."""
        if not self.reason and not self.active:
            self.confirmation.issue(source_stamp, control.attempt)
        else:
            self.confirmation.clear()
        return dict(phase=self.phase, reason=self.reason, name=self.name, count=self.count,
                    active=bool(self.active), attempt=self.attempt, ticket=self.confirmation.ticket,
                    reference=self.reference, output=self.output)
