"""Check the bare-arm feedback and individual MoveIt Servo points before transmission."""

import math

from . import JOINTS
from .dashboard import PERIOD
from .payload import bare_arm_conflict
from .mapping import B, valid_sample

# Nova 5 hardware manual, joint travel in degrees. The simulation URDF rounds radians.
HARDWARE_LIMITS = tuple((-math.radians(a), math.radians(a)) for a in (360, 180, 160, 360, 360, 360))
JOINT_SPEED = math.radians(5.)
MAX_JOINT_SPEED = math.radians(25.)
START_PERCENT = 50
MAX_LINEAR = 0.800
MAX_ANGULAR = math.radians(240.)
FEEDBACK_TIMEOUT = 0.100
SERVO_INPUT_TIMEOUT = 0.080
SERVO_TIMEOUT = 0.100
STOP_MOTION_TIMEOUT = 0.800
STOP_REPLY_TIMEOUT = 1.0
STILL_TIME = 0.050
STILL_SPEED = math.radians(0.1)


class Interlock(RuntimeError):
    """Report a control condition that must inhibit further motion."""

    def __init__(self, reason, *, detail=""):
        """Keep the UI reason stable while retaining measurements for the log."""
        super().__init__(reason)
        self.detail = detail


class MotionStop(Interlock):
    """Reject the step and request a monitored stop without ending the session."""


class TeachExit:
    """Track stationary feedback and fresh releases after leaving backdrive."""

    def __init__(self, deadzone):
        """Discard all prior button and motion history."""
        self.deadzone = deadzone
        self.interrupted = False
        self.reset()

    def reset(self):
        """Require a new quiet interval and release, preserving any feedback fault."""
        self.idle_since = self.ready_since = self.last_input = self.pressed = None
        self.released = False

    def feedback_gap(self):
        """Discard pending gestures and inhibit motion through the end of this session."""
        self.interrupted = True
        self.reset()

    def receive(self, axes, buttons, stamp, available):
        """Track a post-settling release and an optional subsequent B press."""
        if (not available or self.ready_since is None or stamp <= self.ready_since
                or not valid_sample(axes, buttons) or any(abs(x) > self.deadzone for x in axes[4:])):
            self.released = False
            self.pressed = None
            return
        if self.last_input is None or not 0 < stamp - self.last_input < 0.10:
            self.released = False
            self.pressed = None
        self.last_input = stamp
        if sum(buttons) != buttons[B]:
            self.pressed = None
        if self.released and buttons[B] and sum(buttons) == 1:
            self.pressed = stamp
        self.released = not any(buttons)

    def update(self, frame, received, now):
        """Return the inhibited state or a one-shot request using current feedback."""
        if frame.mode == 6 or frame.paused:
            self.reset()
            return "BACKDRIVE" if frame.mode == 6 else "QUEUE PAUSED"
        if (frame.mode != 5 or not frame.enabled or frame.error or frame.collision
                or bare_arm_conflict(frame) or frame.tcp is None
                or not 0 <= now-received < FEEDBACK_TIMEOUT or max(map(abs, frame.velocity)) > STILL_SPEED):
            self.reset()
            return "CHECK ROBOT"
        if self.idle_since is None:
            self.idle_since = received
        if received - self.idle_since < 0.5:
            return "WAIT STILL"
        if self.ready_since is None:
            self.ready_since = now
        if self.pressed is not None and 0 <= now-self.pressed < 0.10:
            self.pressed = None
            return "DISABLE REQUEST"
        return "B TO DISABLE"


class StopCheck:
    """Require both a Stop acknowledgement and fresh, quiet joint feedback."""

    def __init__(self, started, *, normal_release=False):
        """Start timing before the Stop write, excluding earlier feedback."""
        self.started = started
        self.normal_release = normal_release
        self.quiet_since = None

    def complete(self, now, received, frame, acknowledged):
        """Check a fresh sample after the regular feedback and controller guards.

        Args:
            now: Current monotonic time in seconds.
            received: Local monotonic receive time of this frame in seconds.
            frame: Enabled controller feedback with joint velocities in rad/s.
            acknowledged: Whether the matching Stop reply was successful.

        Returns:
            True on acknowledged idle feedback, with sustained low speed for fault stops.

        Raises:
            Interlock: If motion persists or confirmation exceeds its deadline.
        """
        if received <= self.started or max(map(abs, frame.velocity)) > STILL_SPEED:
            self.quiet_since = None
        elif self.quiet_since is None:
            self.quiet_since = received
        quiet = self.quiet_since is not None and (self.normal_release or received - self.quiet_since >= STILL_TIME)
        if now - self.started >= STOP_MOTION_TIMEOUT and not quiet:
            raise Interlock("STOP MOTION")
        if now - self.started >= STOP_REPLY_TIMEOUT:
            if frame.paused or frame.mode == 10:
                raise Interlock("QUEUE PAUSED")
            raise Interlock("STOP TIMEOUT" if not acknowledged else "STOP NOT IDLE")
        return acknowledged and quiet and frame.mode == 5 and not frame.paused


def target_positions(names, points, *, period=PERIOD):
    """Accept only one six-axis position point for the configured Servo period."""
    if len(names) != 6 or set(names) != set(JOINTS) or len(points) != 1:
        raise Interlock("BAD TRAJECTORY")
    point = points[0]
    duration = point.time_from_start.sec + point.time_from_start.nanosec / 1e9
    if (len(point.positions) != 6 or not all(map(math.isfinite, point.positions))
            or abs(duration - period) > 1e-6 or point.velocities or point.accelerations or point.effort):
        raise Interlock("BAD POINT")
    by_name = dict(zip(names, point.positions))
    return tuple(by_name[name] for name in JOINTS)


def validate_joints(angles):
    """Reject malformed feedback without blocking management commands at a travel limit."""
    if len(angles) != 6 or not all(map(math.isfinite, angles)):
        raise Interlock("INVALID JOINTS")


def check_positions(angles, limits, *, measured=None):
    """Check absolute targets, allowing inward ServoP estimates from outside a bound."""
    validate_joints(angles)
    if len(limits) != 6:
        raise Interlock("INVALID JOINTS")
    if measured is not None:
        validate_joints(measured)
    for i, (angle, (low, high)) in enumerate(zip(angles, limits)):
        if low <= angle <= high:
            continue
        if measured is not None and (measured[i] < angle < low or high < angle < measured[i]):
            continue
        raise MotionStop(f"J{i+1} LIMIT")


def check_step(actual, target, limits, previous=None, elapsed=PERIOD, *, percent=START_PERCENT, period=PERIOD):
    """Check ServoJ targets for wraparound, step size, tracking and joint limits.

    Args:
        actual: Measured angles in joint order, in radians.
        target: Absolute, unwrapped Servo target angles in radians.
        limits: Six inclusive joint ranges in radians, in controller order.
        previous: Last accepted target in this stream, or None for the first point.
        elapsed: Monotonic seconds since the previous accepted point.
        percent: Selected hardware preset.
        period: Selected backend's point duration in seconds.

    Raises:
        Interlock: If the complete six-axis sample cannot be accepted.
    """
    validate_joints(actual)
    check_positions(target, limits)
    if previous is not None and (not 0 < elapsed <= SERVO_TIMEOUT or len(previous) != 6
                                 or not all(map(math.isfinite, previous))):
        raise Interlock("TIMING FAULT")
    joint_speed = joint_limit(percent)
    for i, (q, goal) in enumerate(zip(actual, target)):
        if abs(goal - q) > joint_speed * period + 1e-7:
            raise MotionStop(
                f"J{i+1} STEP",
                detail=(f"measured_deg={math.degrees(q):.5f} target_deg={math.degrees(goal):.5f} "
                        f"delta_deg={math.degrees(goal-q):.5f} limit_deg={math.degrees(joint_speed*period):.5f} "
                        f"first_point={previous is None}"))
        if previous is not None:
            if abs(previous[i] - q) > max(2 * JOINT_SPEED, joint_speed) * period + 1e-7:
                raise Interlock(f"J{i+1} TRACKING")
            if abs(goal - previous[i]) > joint_speed * min(elapsed, period) + 1e-7:
                raise Interlock(f"J{i+1} SPEED")


def joint_limit(percent):
    """Keep the original low-speed guard until a faster preset is selected."""
    if not 0 < percent <= 100:
        raise Interlock("INVALID SPEED")
    return max(JOINT_SPEED, MAX_JOINT_SPEED * (percent / 100))


class ArmModel:
    """Cross-check measured and proposed bare-arm poses using MuJoCo kinematics."""

    def __init__(self, path):
        """Load the fixed-base model once without running its actuators or dynamics."""
        import mujoco as mj

        self.mj = mj
        self.model = mj.MjModel.from_xml_path(str(path))
        self.data = mj.MjData(self.model)
        if tuple(self.model.joint(i).name for i in range(self.model.nq)) != JOINTS:
            raise ValueError("Expected the bare Nova 5 joint order.")
        self.model.jnt_range[:] = HARDWARE_LIMITS
        self.limits = self.model.jnt_range
        self.flange = self.data.body("Link6")
        self.arm_geoms = {self.model.geom(f"{name}_collision").id for name in
                          ("base_link", "Link1", "Link2", "Link3", "Link4", "Link5", "Link6")}

    def pose(self, angles):
        """Reject bare-arm self-contact and return flange XYZ and WXYZ."""
        self.data.qpos[:] = angles
        self.mj.mj_forward(self.model, self.data)
        for contact in self.data.contact:
            if contact.geom1 in self.arm_geoms and contact.geom2 in self.arm_geoms:
                raise Interlock("MODEL CONTACT")
        return self.flange.xpos.copy(), self.flange.xquat.copy()

    def measure(self, frame, *, stopping=False, percent=START_PERCENT, compare_tcp=True):
        """Validate controller flags and update the model from measured joints.

        Args:
            frame: Latest controller measurement.
            stopping: Only during a pending Stop, observe a paused queue without
                accepting motion. StopCheck still requires an unpaused idle frame.
            percent: Selected hardware speed preset in percent.
            compare_tcp: Compare the absolute FK pose only for the model-based
                ServoJ route. ServoP integrates from the measured tool vector.
        """
        if frame.collision or frame.mode == 11:
            raise Interlock("ROBOT COLLISION")
        if frame.error or frame.mode == 9:
            raise Interlock("ROBOT ALARM")
        if frame.tcp is None:
            raise Interlock("CHECK FRAME", detail=getattr(frame, "frame_issue", "Invalid TCP reference"))
        if (frame.paused or frame.mode == 10) and not stopping:
            raise Interlock("QUEUE PAUSED")
        if bare_arm_conflict(frame):
            raise Interlock("CHECK PAYLOAD")
        validate_joints(frame.position)
        xyz, quat = self.pose(frame.position)
        if not compare_tcp:
            return xyz, quat
        if max(map(abs, frame.velocity)) > 1.5 * joint_limit(percent):
            raise Interlock("OVERSPEED")
        xyzw = (*quat[1:], quat[0])
        dot = abs(sum(a*b for a, b in zip(xyzw, frame.tcp[3:])))
        if math.dist(xyz, frame.tcp[:3]) > 0.003 or dot < math.cos(math.radians(0.5) / 2):
            raise Interlock("FK MISMATCH")
        return xyz, quat

    def check(self, frame, target, previous, elapsed, *, percent=START_PERCENT, period=PERIOD):
        """Return measured and target FK poses after joint, contact and TCP checks."""
        check_step(frame.position, target, self.limits, previous, elapsed, percent=percent, period=period)
        xyz, quat = self.measure(frame, percent=percent)
        next_xyz, next_quat = self.pose(target)
        # Allow a small finite-step FK tolerance at the faster presets.
        linear = max(0.020, MAX_LINEAR * (percent / 100) * 1.02)
        angular = max(math.radians(6.), MAX_ANGULAR * (percent / 100) * 1.02)
        if (math.dist(xyz, next_xyz) > linear * period or
                abs(quat @ next_quat) < math.cos(angular * period / 2)):
            raise Interlock("TCP STEP")
        return (xyz, quat), (next_xyz, next_quat)
