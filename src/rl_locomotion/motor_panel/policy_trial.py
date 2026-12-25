"""Finite, operator-held D1 policy trials sharing the existing UDP session."""

import math
import secrets
from time import monotonic

from ..hardware.lowlevel import Command, Target
from .udp_jog import issue, physical_fault, pulse_target


# Custom trials initially vary time alone. The span is measured from the
# starting encoders, independently of the scaled step from each new reading.
MODES = {
    "probe": {"scale": 0.04, "seconds": 0.30},
    "custom": {"scale": 0.04, "seconds": 1.0, "span": 0.02},
    "getup": {"scale": 1.0, "seconds": 6.0},
}
HOLD_TIMEOUT = 0.20
MAX_AGE = 0.05
DECISION_TIMEOUT = 0.10


def _settings(mode, body, dt, leg_scale):
    """Validate one hold and keep the requested duration alongside its frame budget."""
    if mode != "custom":
        settings = MODES[mode].copy()
        if mode == "probe":
            settings["span"] = settings["scale"] * leg_scale
    else:
        params = body.get("settings")
        if (not isinstance(params, dict) or params.keys() != MODES["custom"].keys()
                or any(type(x) not in (int, float) or not 0 < x < math.inf for x in params.values())):
            raise ValueError("Expected positive finite scale, seconds and span.")
        try:
            settings = {key: float(value) for key, value in params.items()}
        except OverflowError as exc:
            raise ValueError("Trial parameters exceed the numeric range.") from exc
    frames = settings["seconds"] / dt
    if not math.isfinite(frames):
        raise ValueError("Trial duration exceeds the numeric range.")
    # Match the web preview. Ignore floating-point noise at exact frame boundaries.
    settings["frames"] = max(1, math.floor(frames + 1e-9))
    return settings


class PolicyTrial:
    """Own one motion attempt per handshake. All calls run under the UDP lock."""

    def __init__(self, session):
        """Bind the D1 actor and reject incompatible control periods or profiles."""
        self.session = session
        self.preview = session.telemetry.preview
        cfg = self.preview.config
        if (not math.isclose(self.preview.dt, 0.02) or cfg["motion"] != "sport"
                or cfg["wheelMode"] != "drive" or not 0 < cfg["legScale"] <= 0.5
                or not 0 < cfg["wheelScale"] <= 6.2):
            raise ValueError("Expected a 50 Hz D1 getup actor with sport and drive gains.")
        self.settings = None
        self.capture = self.ticket = self.mode = self.started = None
        self.count = 0
        self.command = self.fault = self.last = None
        self.hold_until = 0

    @staticmethod
    def _usable(ros):
        """Accept only fresh, paired observations with a completed prediction."""
        return (ros.get("prediction", {}).get("status") == "ok" and not ros.get("stale", True)
                and ros.get("age") is not None and ros["age"] <= MAX_AGE * 1000)

    def preflight(self, ros):
        """Check availability before even attempting a whole-body handshake."""
        capture = self.session.telemetry.capture
        if not capture or not capture.ready or not capture.active:
            return "capture"
        if ros.get("enabled") is not True:
            return "sdk"
        if not self._usable(ros):
            return "observation"
        if ros.get("owner") not in ("", "robot_remote"):
            return "ownership"
        return None

    def bind(self, ros):
        """Bind a ready recorder to this handshake without enabling motor output."""
        if self.preflight(ros):
            raise ValueError("Policy trial preflight failed.")
        self.capture = self.session.telemetry.capture
        self.settings = None
        self.mode = self.ticket = self.started = None
        self.count = 0
        self.fault = self.last = self.command = None
        self.capture.event("handshake", None)

    def _blocked(self, ros, now):
        """Check shared interlocks and the two independent sources of feedback."""
        session = self.session
        if not self.capture or not self.capture.active or session.telemetry.capture is not self.capture:
            return "capture"
        if ros.get("enabled") is not True:
            return "sdk"
        if self.started is None and not self._usable(ros):
            return "observation"
        problem = session._jog_block(ros, now)
        if problem:
            self.fault = problem
            return problem["reason"]
        return None

    def snapshot(self, ros, now):
        """Issue a single-use motion ticket only while all readiness checks pass."""
        active = self.session.info["active"]
        if self.started is None:
            self.fault = None
        reason = (None if self.mode else self._blocked(ros, now)) if active else self.preflight(ros)
        if not active or self.mode or reason:
            self.ticket = None
        elif not self.ticket:
            self.ticket = secrets.token_hex(16)
        return dict(ticket=self.ticket, mode=self.mode, count=self.count,
                    running=bool(active and self.mode), blocked=reason, detail=self.fault,
                    last=self.last, settings=self.settings)

    def request(self, body, begin):
        """Arm one confirmed hold or renew it from the initiating page only."""
        session = self.session
        now = monotonic()
        if (not session.lease or body.get("lease") != session.lease or session.stop_reason
                or not session.info["active"] or session.closed):
            raise ValueError("Inactive trial session.")
        if begin:
            mode = body.get("mode")
            fields = {"lease", "ticket", "mode", "record"}
            if mode == "custom":
                fields.add("settings")
            if (not self.ticket or self.mode or not isinstance(mode, str) or mode not in MODES
                    or set(body) != fields
                    or body["ticket"] != self.ticket or body["record"] != self.capture.name
                    or self._blocked(session.telemetry.state(), now)):
                raise ValueError("Policy trial is not eligible.")
            self.settings = _settings(mode, body, self.preview.dt, self.preview.config["legScale"])
            self.ticket = None
            self.fault = None
            self.mode = mode
            self.capture.event("armed", mode, self.settings)
        else:
            if (not self.mode or set(body) != {"lease", "mode"} or body["mode"] != self.mode
                    or now >= self.hold_until):
                raise ValueError("Inactive policy hold.")
            if self.started is None:
                if self._blocked(session.telemetry.state(), now):
                    raise ValueError("Policy feedback is unavailable.")
                self.origin = [r.position for r in session.info["rows"]]
                self.consumed = 0
                self.peak_skew_ms = self.peak_difference = 0.0
                session.telemetry.trial_history(True)
                self.started = self.last_send = self.next_send = monotonic()
                # Allow one control period for the first observation, never extend for missed frames.
                self.deadline = self.started + (self.settings["frames"] + 1) * self.preview.dt
                self.capture.event("start", self.mode)
        # The first request only arms. A separate, timely hold is required to move.
        self.hold_until = now + HOLD_TIMEOUT

    def observe(self, rows):
        """Latch hardware and estimated PD limit faults between decisions."""
        if self.started is None or self.fault:
            return
        for name, row in zip(self.session.names, rows, strict=True):
            limits = self.session.limits[name]
            if not row.enabled:
                self.fault = issue("sensor_status", "enabled", 0, 1, axis=name)
            else:
                self.fault = physical_fault(name, limits, *row[:3])
            if not self.fault and self.command:
                self.fault = _target_fault(name, limits, row, self.command.axes[name])
            if self.fault:
                return

    def _build(self, ros):
        """Apply policy increments and clip leg targets in the latest UDP coordinates."""
        session, preview = self.session, self.preview
        scale = self.settings["scale"]
        predicted = ros["prediction"]
        if not all(math.isfinite(x) for x in (*predicted["action"], *predicted["targets"])):
            return None
        axes, applied = {}, []
        for i, name in enumerate(session.names):
            row = session.info["rows"][i]
            gains = preview.config["gains"][i]
            limits = session.limits[name]
            sign = float(preview.sign[i])
            goal = predicted["targets"][i]
            if limits["position"] is None:
                velocity = sign * goal * scale
                target = pulse_target(row.position, True, velocity, gains)
                applied.append(predicted["action"][i] * scale)
            else:
                # Never send an absolute MJCF angle. The fitted zero cancels in the delta.
                current = sign * ros["q"][i] + float(preview.offset[i])
                delta = sign * (goal - current) * scale
                position = row.position + delta
                if not math.isfinite(position):
                    return None
                # The encoder can move after the ROS observation was clipped in MJCF.
                low, high = limits["position"]
                if self.mode != "getup":
                    span = self.settings["span"]
                    step = scale * preview.config["legScale"]
                    low = max(low, self.origin[i] - span, row.position - step)
                    high = min(high, self.origin[i] + span, row.position + step)
                    if low > high:
                        # No legal target satisfies both requested ranges.
                        return None
                position = min(high, max(low, position))
                # A second subtraction and addition can round a boundary target out of range.
                target = Target(position, 0.0, 0.0, gains["kp"], gains["kd"])
                applied.append(predicted["action"][i] if self.mode == "getup" else
                               sign * (position - row.position) / preview.config["legScale"])
            problem = _target_fault(name, limits, row, target)
            if problem:
                if problem["reason"] != "invalid":
                    self.fault = problem
                return None
            axes[name] = target
        self.applied = applied
        self.command = Command(axes, session.lights)
        return self.command.pack()

    def _expired(self, now):
        """End a bounded hold or a sustained loss of usable decisions."""
        if not self.capture.active or self.capture is not self.session.telemetry.capture:
            return "capture"
        if self.mode and now >= self.hold_until:
            return "hold_timeout"
        if self.started is None:
            return None
        if self.fault:
            return self.fault["reason"]
        if self.count >= self.settings["frames"] or now >= self.deadline:
            return "complete"
        if now - self.last_send >= DECISION_TIMEOUT:
            return "decision_timeout"
        return None

    def tick(self, now):
        """Keep polling safety signals, sending only the latest usable decision when due."""
        reason = self._expired(now)
        if reason or self.started is None:
            return reason, None
        ros = self.session.telemetry.state()
        clock = monotonic()
        reason = self._blocked(ros, clock)
        if reason:
            return reason, None

        # Asynchronous sensor pairs are diagnostics, never a motion interlock.
        skew = abs(int(ros["stamp"]) - int(self.session.info["stamp"]) * 1_000_000)
        self.peak_skew_ms = max(self.peak_skew_ms, skew / 1e6)
        for name, row, angle in zip(self.session.names, self.session.info["rows"], ros["q"], strict=True):
            if self.session.limits[name]["position"] is not None:
                self.peak_difference = max(self.peak_difference, abs(row.position - angle))

        decision = ros.get("decision", 0)
        if clock < self.next_send or decision <= self.consumed or "prediction" not in ros:
            return None, None
        self.consumed = decision
        if not self._usable(ros):
            return None, None
        self.stamp = int(ros["stamp"])
        payload = self._build(ros)
        reason = self._expired(monotonic())
        return reason, None if reason else payload

    def sent(self, seq):
        """Advance the 50 Hz schedule without playing delayed decisions in a burst."""
        self.count += 1
        self.last_send = monotonic()
        dt = self.preview.dt
        # Keep the nominal cadence under small jitter. Rebase after a late send
        # instead of allowing a compressed interval to end the trial.
        if self.count == 1 or self.last_send - self.next_send >= dt / 2:
            self.next_send = self.last_send
        self.next_send += dt
        self.last = dict(seq=seq, targets=[self.command.axes[n] for n in self.session.names])
        self.consumed = self.session.telemetry.mark_sent(self.applied)

    def finish(self, reason):
        """End this hold permanently and separate subsequent preview history."""
        detail = dict(sent=self.count, fault=self.fault)
        if self.started is not None:
            self.session.telemetry.trial_history(False)
            detail.update(skipped=self.consumed - self.count, max_ros_udp_ms=self.peak_skew_ms,
                          max_leg_difference_rad=self.peak_difference)
        if self.capture:
            self.capture.event(reason, self.mode, detail)


def _target_fault(name, limits, row, target):
    """Check the full PD and feedforward effort against the existing axis ratings."""
    effort = (target.kp * (target.position - row.position)
              + target.kd * (target.velocity - row.velocity) + target.effort)
    if not all(math.isfinite(x) for x in (*target, effort)):
        return issue("invalid", "predicted", None, limits["effort"], axis=name)
    return physical_fault(name, limits, target.position, target.velocity, effort, requested=True)
