"""Finite, operator-initiated ZSM-1 pulses for a mechanically supported robot."""

import math
import secrets

from ..hardware.lowlevel import Command, Target
from .joint_drive import jog_delta, jog_field


INTERVAL = 0.010
RELEASE_FRAMES = 3


def axis_profiles(group, motion_gains, wheel_modes):
    """Copy resolved Sim2Motor gains into named, server-owned single-axis presets."""
    if group == "wheel":
        return {mode: dict(kp=0.0, kd=pair["kd"], ff_per_rad_s=pair["ff_per_rad_s"])
                for mode, pair in wheel_modes.items()}
    return {motion: dict(**groups[group], ff_per_rad_s=0.0)
            for motion, groups in motion_gains.items()}


def pulse_target(origin, wheel, offset, gains):
    """Build the same five output-side fields for the bench and the UDP sender."""
    velocity = offset if wheel else 0.0
    return Target(origin if wheel else origin + offset, velocity,
                  velocity * gains["ff_per_rad_s"], gains["kp"], gains["kd"])


def hardware_limits(axes, mapping, measured=None):
    """Resolve UDP limits in raw encoder coordinates for the configured robot.

    Args:
        axes: Named motor specifications in hardware order.
        mapping: Display signs and offsets for estimating unmeasured joint travel.
        measured: Optional raw position intervals in radians keyed by leg motor.

    Returns:
        Limits for each motor. Wheel rotation has no position limit.
    """
    if mapping is None:
        raise ValueError("A position mapping is required for UDP leg travel checks.")
    if measured is None:
        measured = {}
    legs = {a["name"] for a in axes if jog_field(a["name"]) == "position"}
    if not isinstance(measured, dict) or not measured.keys() <= legs:
        raise ValueError("Measured encoder limits must name known leg motors.")
    limits = {}
    for axis, sign, offset in zip(axes, *mapping, strict=True):
        name = axis["name"]
        wheel = jog_field(name) == "velocity"
        bounds = None
        if name in measured:
            bounds = measured[name]
            if (not isinstance(bounds, (list, tuple)) or len(bounds) != 2
                    or not all(type(x) in (int, float) and math.isfinite(x) for x in bounds)
                    or bounds[0] >= bounds[1]):
                raise ValueError(f"Invalid measured encoder limits for {name}.")
        elif not wheel:
            if name.endswith("hip_roll"):
                degrees = (-30, 39.9) if name[1] == "l" else (-39.9, 30)
            elif name.endswith("hip_pitch"):
                degrees = (-140, 140)
            else:
                degrees = (-160, 160)
            lo, hi = axis["limits"]
            lo, hi = max(lo, math.radians(degrees[0])), min(hi, math.radians(degrees[1]))
            if sign not in (-1, 1) or not math.isfinite(offset) or lo >= hi:
                raise ValueError("Invalid joint limits or encoder mapping.")
            bounds = sorted(float(sign * (q - offset)) for q in (lo, hi))
        limits[name] = dict(position=bounds, measured=name in measured,
                            speed=(1200 if wheel else 190) * math.tau / 60,
                            effort=min(33.0 if wheel else 150.0, axis["limit"]))
    return limits


def issue(reason, field, value, limit, unit="", axis=None):
    """Describe a failed check using the offending measurement and its boundary."""
    return dict(reason=reason, field=field, value=value, limit=limit, unit=unit, axis=axis)


def physical_fault(name, limits, position, velocity, effort, *, requested=False):
    """Check feedback at the measured precision and targets at full precision."""
    bounds = limits["position"]
    # The measured endpoints were read from the four-decimal UDP display.
    q = round(position, 4) if not requested and limits.get("measured") else position
    if bounds and not bounds[0] <= q <= bounds[1]:
        return issue("limit", "target_position" if requested else "position", position,
                     bounds, "rad", name)
    if abs(velocity) > limits["speed"]:
        return issue("limit", "target_speed" if requested else "speed", abs(velocity),
                     limits["speed"], "rad/s", name)
    if abs(effort) > limits["effort"]:
        return issue("limit", "predicted" if requested else "effort", abs(effort),
                     limits["effort"], "N·m", name)
    return None


class UdpJog:
    """Build full frames from a single encoder snapshot under the session lock."""

    def __init__(self, names, profiles, limits):
        """Bind the bench's per-axis profiles without arming any actuator."""
        self.names = tuple(names)
        self.profiles = profiles
        self.limits = limits
        self.ticket = self.origin = None
        self.next_send = 0
        self.status = dict(active=False, phase="idle", count=0)

    @property
    def active(self):
        """Return whether the session still needs to send pulse or release frames."""
        return self.status["active"]

    def snapshot(self, blocked):
        """Bind one request token to a ready session, without a cooldown."""
        if blocked or self.active:
            self.ticket = None
        elif not self.ticket:
            self.ticket = secrets.token_hex(16)
        return dict(self.status, ticket=self.ticket, reason=blocked and blocked["reason"],
                    blockDetail=blocked)

    def start(self, body, rows, lights, now):
        """Bind one pulse to current feedback and reject impossible trajectories."""
        if (self.active or not self.ticket or body.get("ticket") != self.ticket
                or set(body) != {"ticket", "name", "delta", "duration", "profile"}):
            raise ValueError("Invalid UDP jog request.")
        name, delta, duration = body["name"], body["delta"], body["duration"]
        if (name not in self.names or type(delta) not in (int, float)
                or type(duration) not in (int, float) or delta == 0 or duration <= 0):
            raise ValueError("Expected a known axis, nonzero peak and positive duration.")
        try:
            delta, duration = float(delta), float(duration)
        except OverflowError as exc:
            raise ValueError("UDP jog values must be representable as doubles.") from exc
        if not math.isfinite(delta) or not math.isfinite(duration):
            raise ValueError("Expected finite UDP jog parameters.")
        profile = body["profile"]
        if not isinstance(profile, str) or profile not in self.profiles[name]:
            raise ValueError("Unknown calibrated profile for this axis.")
        self.profile, self.gains = profile, self.profiles[name][profile]
        self.index = self.names.index(name)
        self.wheel = jog_field(name) == "velocity"
        self.delta, self.duration = delta, duration
        self.origin = tuple(row.position for row in rows)
        self.rows = rows
        self.last_position = list(self.origin)
        self.displacement = [0.0] * len(self.names)
        self.target = None
        # For a sin² position pulse the peak speed is pi*abs(delta)/duration.
        velocity = abs(delta) if self.wheel else math.pi * (abs(delta) / duration)
        peak = pulse_target(self.origin[self.index], self.wheel, delta, self.gains)
        if not all(math.isfinite(x) for x in (*peak, velocity)):
            raise ValueError("UDP pulse trajectory overflows double precision.")
        # Both ends of the pulse are commanded at full precision, including q0.
        limit = self.limits[name]
        problem = (physical_fault(name, limit, self.origin[self.index], 0, 0, requested=True)
                   or physical_fault(name, limit, peak.position, velocity, peak.effort, requested=True))
        # Zero gains deliberately relinquish all unselected axes. This cannot
        # support the body or brake a wheel, even when the target velocity is zero.
        self.passive = Command({n: Target(q, 0, 0, 0, 0)
                                for n, q in zip(self.names, self.origin, strict=True)}, lights)
        self.started = self.next_send = now
        self.reason = self.ending = None
        self.peak_offset = -1.0
        self.status = dict(active=True, phase="running", count=0, releases=0, name=name,
                           profile=profile, peakTarget=None, detail=None, passivePeak=None,
                           attempt=self.ticket, peakSpeed=0.0, peakTravel=0.0, fault=None)
        self.ticket = None
        if problem:
            self.status.update(active=False, phase="blocked", fault=problem["reason"], detail=problem)
            return problem
        return None

    def stop(self, attempt):
        """End this exact pulse early, allowing only passive frames from now on."""
        if not self.active or self.status["attempt"] != attempt:
            raise ValueError("No matching UDP jog.")
        if self.ending is None:
            self.ending = "stopped"
            self.next_send = 0

    def observe(self, rows):
        """Measure passive coupling without imposing arbitrary motion thresholds."""
        if not self.active:
            return
        self.rows = rows
        for i, (name, row) in enumerate(zip(self.names, rows, strict=True)):
            if self.limits[name]["position"] is None:
                self.displacement[i] += math.remainder(row.position - self.last_position[i], math.tau)
                self.last_position[i] = row.position
            else:
                self.displacement[i] = row.position - self.origin[i]
            travel, speed = abs(self.displacement[i]), abs(row.velocity)
            if i == self.index:
                self.status["peakSpeed"] = max(self.status["peakSpeed"], speed)
                self.status["peakTravel"] = max(self.status["peakTravel"], travel)
            elif not self.status["passivePeak"] or travel > self.status["passivePeak"]["travel"]:
                self.status["passivePeak"] = dict(axis=name, travel=travel)
            problem = (issue("sensor_status", "enabled", row.enabled, 1, axis=name)
                       if row.enabled != 1 else physical_fault(name, self.limits[name], *row[:3]))
            if problem:
                self.interrupt(problem["reason"], problem)
                return
        if self.target is not None and not self.ending:
            self._check_target()

    def _check_target(self):
        """Check estimated PD plus feedforward torque against the output-side rating."""
        row, target = self.rows[self.index], self.target
        effort = (target.kp * (target.position - row.position)
                  + target.kd * (target.velocity - row.velocity) + target.effort)
        name = self.names[self.index]
        problem = physical_fault(name, self.limits[name], target.position, target.velocity,
                                 effort, requested=True)
        if problem:
            self.interrupt(problem["reason"], problem)

    def interrupt(self, reason, detail=None):
        """Latch the first trigger so clearing the condition cannot resume a pulse."""
        if self.active and not self.reason:
            self.reason = reason
            self.status["detail"] = detail
            self.ending = "interrupted"
            self.next_send = 0

    def payload(self, now):
        """Return one due frame without catching up after scheduling delays."""
        if not self.active or now < self.next_send:
            return None
        elapsed = now - self.started
        if elapsed >= self.duration and not self.ending:
            self.ending = "finished"
        if not self.ending:
            self.offset = jog_delta(self.delta, elapsed, self.duration)
            self.target = pulse_target(self.origin[self.index], self.wheel, self.offset, self.gains)
            self._check_target()
        if self.ending:
            if not self.status["count"]:
                # Even a passive frame changes actuator behavior. A canceled
                # request that never sent a target must not touch any joint.
                self.status.update(active=False, phase=self.ending, fault=self.reason)
                return None
            return self.passive.pack()
        axes = dict(self.passive.axes)
        axes[self.names[self.index]] = self.target
        return Command(axes, self.passive.lights).pack()

    def sent(self, now):
        """Count only locally accepted datagrams and finish after the release burst."""
        self.status["count"] += 1
        if not self.ending and abs(self.offset) > self.peak_offset:
            # Use an actual locally accepted frame, never the ideal continuous peak.
            self.peak_offset = abs(self.offset)
            self.status["peakTarget"] = self.target._asdict()
        self.next_send = now + INTERVAL
        if self.ending:
            self.status["releases"] += 1
            if self.status["releases"] >= RELEASE_FRAMES:
                self.status.update(active=False, phase=self.ending, fault=self.reason)

    def abandon(self, reason):
        """Record an interrupted session without implying that release was received."""
        if self.active:
            self.status.update(active=False, phase="interrupted", fault=self.reason or reason)
        self.ticket = None
