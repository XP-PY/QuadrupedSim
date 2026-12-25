"""Receive D1 status over SSH without giving the browser an SSH command channel."""

import json
from math import isfinite
from pathlib import Path
import re
import shlex
import subprocess
from threading import Lock, Thread
from time import monotonic, monotonic_ns

from . import policy_capture
from .joint_drive import validate_jog


def bridge_script(allow_control, topics=None, names=(), *, preview_period=None):
    """Include motor publishing only for two explicitly supplied ROS endpoints."""
    reader = Path(__file__).with_name("reader.py").read_text(encoding="utf-8")
    if preview_period is not None:
        if allow_control or topics or not isfinite(preview_period) or preview_period <= 0:
            raise ValueError("Policy preview requires read-only telemetry and a positive period.")
        return reader + f"\nmain(preview_period={float(preview_period)!r})"
    if topics:
        if (not allow_control or len(topics) != 2 or len(set(topics)) != 2
                or not all(re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", t) for t in topics)
                or len(names) != 16 or len(set(names)) != 16
                or not all(re.fullmatch(r"[a-z0-9_]+", name) for name in names)):
            raise ValueError("Expected two distinct absolute ROS topics and 16 hardware names.")
    if not allow_control:
        return reader + "\nmain()"
    action = Path(__file__).with_name("control_request.py").read_text(encoding="utf-8")
    if topics:
        drive = Path(__file__).with_name("joint_drive.py").read_text(encoding="utf-8")
        factory = (f"partial(JointDrive, names={tuple(names)!r}, reference={topics[0]!r}, "
                   f"output={topics[1]!r}, confirmation=Confirmation())")
        return "\n".join((reader, action, drive, f"main(ControlRequest, {factory})"))
    return reader + "\n" + action + "\nmain(ControlRequest)"


def reorder(frame, names):
    """Reject partial data and reorder the entire ROS frame by hardware name."""
    source = frame["names"]
    if not isinstance(source, list) or len(source) != 16 or set(source) != set(names):
        raise ValueError("Invalid joint names.")
    result = {}
    for key in ("q", "v", "effort"):
        values = frame[key]
        if len(values) != 16 or any(type(v) not in (int, float) or not isfinite(v) for v in values):
            raise ValueError("Invalid joint values.")
        result[key] = [values[source.index(n)] for n in names]
    for key in ("echo", "sensor", "echoVelocity"):
        row = frame.get(key, {})
        if not isinstance(row, dict) or (row and set(row) != set(names)):
            raise ValueError("Invalid optional feedback.")
        result[key] = [row.get(n) for n in names]
    messages = frame.get("sensorMessages", {})
    if not isinstance(messages, dict) or not set(messages).issubset(names):
        raise ValueError("Invalid sensor messages.")
    result["sensorMessages"] = [messages.get(n) for n in names]
    for key in ("enabled", "hw", "sw"):
        if frame[key] is not None and type(frame[key]) is not bool:
            raise ValueError("Expected a boolean status.")
    for key in ("owner", "motion", "mode", "control", "enabled", "hw", "sw", "stamp"):
        result[key] = frame[key]
    for key in ("request", "drive", "interfaces", "ownerStamp", "sensorComplete", "sensorStamp",
                "motionStamp", "motionMode", "imu"):
        if key in frame:
            result[key] = frame[key]
    json.dumps(result, allow_nan=False)
    return result


class Telemetry:
    """Publish fresh telemetry and optionally log each policy decision before polling."""

    def __init__(self, names, robot, known_hosts=None, *, allow_control=False, topics=None, preview=None):
        """Start the bridge with an optional fixed command pipe for control requests."""
        self.names = names
        self.allow_control = allow_control
        self.last_ticket = None
        self.last_sdk_ticket = None
        self.topics = topics
        self.preview = preview
        self.capture = None
        self.decision = None
        self.applied = None
        self.reset_history = False
        self.receiving = True
        self.last_jog = None
        self.lock = Lock()
        self.frame = {}
        self.arrival = None
        reader = bridge_script(allow_control, topics, names, preview_period=preview.dt if preview else None)
        remote = "source /opt/runtime/env.bash >/dev/null && exec python3 -Bu -c " + shlex.quote(reader)
        ssh = ["ssh", "-T", "-o", "ForwardAgent=no", "-o", "ClearAllForwardings=yes",
               "-o", "ServerAliveInterval=3", "-o", "ServerAliveCountMax=2",
               "-o", "ConnectTimeout=6", "-o", "UpdateHostKeys=no"]
        if known_hosts:
            ssh.extend(["-o", f"UserKnownHostsFile={known_hosts}", "-o", "StrictHostKeyChecking=yes"])
        self.proc = subprocess.Popen(
            [*ssh, "--", robot, "bash -c " + shlex.quote(remote)],
            stdin=subprocess.PIPE if allow_control else subprocess.DEVNULL,
            stdout=subprocess.PIPE, text=True, errors="replace",
        )
        self.thread = Thread(target=self._receive, daemon=True)
        self.thread.start()

    def _receive(self):
        """Seal a running trial when SSH closes, including unexpected disconnects."""
        try:
            self._read_frames()
        finally:
            with self.lock:
                self.receiving = False
                if self.capture:
                    self.capture.stop("telemetry")

    def _read_frames(self):
        """Discard startup output, invalid values, repeated and out-of-order samples."""
        last = -1
        for line in self.proc.stdout:
            try:
                frame = reorder(json.loads(line), self.names)
                stamp = int(frame["stamp"])
            except (KeyError, TypeError, ValueError, OverflowError):
                continue
            if stamp <= last:
                continue
            last = stamp
            arrival_ns = monotonic_ns()
            now = arrival_ns / 1e9
            if self.preview:
                with self.lock:
                    if self.reset_history:
                        self.preview.previous = None
                        self.reset_history = False
                    if self.decision is not None:
                        self.decision += 1
                        frame["decision"] = self.decision
                        # Publish fault and ownership bits while inference is pending.
                        self.frame, self.arrival = frame.copy(), now
                    applied = self.applied
                    capture = self.capture if self.capture and self.capture.active else None
                # The UDP worker must keep processing feedback and releases during inference.
                trace = {} if capture else None
                frame["prediction"] = self.preview.predict(frame, now, trace=trace, applied=applied)
                if capture:
                    capture.sample(arrival_ns, frame, trace)
            with self.lock:
                self.frame, self.arrival = frame, now

    def trial_history(self, running):
        """Isolate preview history from the first and last physical decision."""
        with self.lock:
            self.reset_history = True
            self.applied = [0.0] * len(self.names) if running else None
            self.decision = 0 if running else None

    def mark_sent(self, applied):
        """Set the sent action and return the last decision begun with older history."""
        with self.lock:
            self.applied = applied
            return self.decision

    def start_capture(self, body):
        """Start one trial with fresh encoder data, even while waiting for the IMU."""
        with self.lock:
            if (not self.preview or set(body) != {"note"} or not self.receiving
                    or self.proc.poll() is not None or self.arrival is None
                    or monotonic() - self.arrival > 0.5 or (self.capture and not self.capture.done)):
                raise ValueError("Policy capture is unavailable.")
            self.capture = policy_capture.PolicyCapture(policy_capture.CAPTURE_ROOT, body["note"], self.preview)
            return {"name": self.capture.name}

    def stop_capture(self, body):
        """Stop only the requested trial without stopping preview inference."""
        with self.lock:
            if not self.capture or not self.capture.active or body != {"name": self.capture.name}:
                raise ValueError("No matching policy capture.")
            self.capture.stop("manual_stop")

    def capture_status(self):
        """Expose the same trial in every browser tab, including the simulation tab."""
        with self.lock:
            return self.capture.snapshot() if self.capture else None

    def state(self):
        """Keep the last pose visible on dropout but never reuse stale safety indicators."""
        with self.lock:
            state = self.frame.copy()
            age = monotonic() - self.arrival if self.arrival is not None else None
        disconnected = self.proc.poll() is not None
        stale = disconnected or age is None or age > 0.5
        if stale or age > 0.1:
            state.pop("prediction", None)
        if stale:
            for key in ("owner", "motion", "mode", "control", "enabled", "hw", "sw"):
                state[key] = None
            request = state.pop("request", None)
            state.pop("interfaces", None)
            state.pop("drive", None)
            # A stale read must not prevent a manual cancel of this exact goal.
            if request and request["busy"] and not disconnected:
                state["pendingAttempt"] = request["attempt"]
        state.update(stale=stale, disconnected=disconnected,
                     age=None if age is None else round(age * 1000))
        return state

    def control(self, verb, body):
        """Forward confirmed actions and stop requests bound to the original operation."""
        with self.lock:
            if not self.allow_control or self.proc.poll() is not None:
                raise ValueError("Control bridge unavailable.")
            request = self.frame.get("request", {})
            if verb not in ("cancel", "jog_stop") and (not self.arrival or monotonic() - self.arrival > 0.5):
                raise ValueError("Fresh telemetry required.")
            drive = self.frame.get("drive", {})
            if verb == "apply":
                ticket = request.get("ticket")
                if (not ticket or self.last_ticket == ticket
                        or not request["available"] or not request["quiet"]
                        or self.frame["owner"] not in ("", "robot_remote")
                        or self.frame["motion"] != 4 or request["busy"]
                        or set(body) != {"ticket", "confirmHighPriority", "manualRelease"}
                        or body["manualRelease"] is not True
                        or body["confirmHighPriority"] is not True
                        or body["ticket"] != ticket):
                    raise ValueError("Request is not eligible.")
                self.last_ticket = ticket
                line = f"apply {ticket} {int(self.frame['stamp'])}\n"
            elif verb == "cancel":
                attempt = body.get("attempt")
                if (not self.last_ticket or set(body) != {"attempt"} or attempt != self.last_ticket
                        or (request.get("attempt") == attempt and not request.get("busy"))):
                    raise ValueError("No matching control request.")
                line = f"cancel {self.last_ticket}\n"
            elif verb == "set_enable":
                sdk = request.get("sdk", {})
                ticket = sdk.get("ticket")
                if (not ticket or self.last_sdk_ticket == ticket or not sdk["available"]
                        or set(body) != {"ticket", "enabled", "confirm"}
                        or body["ticket"] != ticket or body["confirm"] is not True
                        or type(body["enabled"]) is not bool):
                    raise ValueError("SDK setting is not eligible.")
                self.last_sdk_ticket = ticket
                line = f"set_enable {ticket} {int(self.frame['stamp'])} {int(body['enabled'])}\n"
            elif verb == "jog" and self.topics:
                ticket = drive.get("ticket")
                if (set(body) != {"name", "delta", "duration", "confirm", "ticket"}
                        or body["confirm"] is not True or not ticket or body["ticket"] != ticket
                        or self.last_jog == ticket or drive["active"] or drive["reason"]
                        or request.get("phase") != "accepted" or not request["busy"]
                        or not request["granted"] or request["lost"] or request["cancel_reason"]
                        or self.frame["owner"] != request["name"] or self.frame["enabled"] is not True):
                    raise ValueError("Single-axis output unavailable.")
                name, delta, duration = body["name"], body["delta"], body["duration"]
                validate_jog(self.names, name, delta, duration)
                self.last_jog = ticket
                line = f"jog {ticket} {int(self.frame['stamp'])} {name} {delta} {duration}\n"
            elif verb == "jog_stop" and self.topics and self.last_jog and body == {"attempt": self.last_jog}:
                line = f"jog_stop {self.last_jog}\n"
            else:
                raise ValueError("Unsupported control operation.")
            try:
                self.proc.stdin.write(line)
                self.proc.stdin.flush()
            except OSError as exc:
                raise ValueError("Control bridge unavailable.") from exc

    def close(self):
        """Flush the current trial and close SSH without changing hardware settings."""
        with self.lock:
            self.receiving = False
            if self.capture:
                self.capture.stop("shutdown")
        if self.proc.stdin:
            try:
                self.proc.stdin.close()
                self.proc.wait(timeout=2.5)
            except (OSError, subprocess.TimeoutExpired):
                pass
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self.thread.join(timeout=1)
        self.proc.stdout.close()
        if self.capture:
            self.capture.worker.join()
