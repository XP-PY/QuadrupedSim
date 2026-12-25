"""Operator-confirmed UDP sessions for observation, single-axis or policy trials."""

import secrets
from select import select
from socket import AF_INET, SOCK_DGRAM, socket
from threading import Lock, Thread
from time import monotonic, monotonic_ns

from ..hardware.lowlevel import Ack, Frame, HANDSHAKE, HEADER, Kind, MAX_PAYLOAD, State, WIRE_NAMES
from .udp_capture import CAPTURE_ROOT, UdpCapture, review
from .udp_jog import UdpJog, issue, physical_fault
from .policy_trial import PolicyTrial

OWNER = "robot_lowlevel_server"
HEARTBEAT = 0.1
PAGE_TIMEOUT = 2.0


def _blocked(ros, starting):
    """Check emergency switches and availability of the control channel."""
    if ros.get("hw") is True or ros.get("sw") is True or ros.get("motion") == 1:
        source = "hw" if ros.get("hw") else "sw" if ros.get("sw") else "motion"
        return issue("estop", source, 1, 0)
    if ros.get("stale", True):
        return issue("telemetry", "ros_age", ros.get("age"), 500, "ms")
    if ros.get("ownerStamp") is None or ros.get("hw") is not False:
        return issue("telemetry", "status", "unknown", "online")
    if not starting and ros.get("enabled") is False:
        return issue("sdk", "sdk", 0, 1)
    return None


class UdpSession:
    """Own at most one connected UDP socket for a single confirmed attempt."""

    def __init__(self, telemetry, endpoint, names, *, jog_profiles=None, limits=None,
                 capture_root=CAPTURE_ROOT, policy_trial=False):
        """Fix the peer and sample order at startup without sending any packets."""
        if (telemetry is None or telemetry.allow_control or telemetry.topics or len(names) != 16
                or set(names) != set(WIRE_NAMES)):
            raise ValueError("UDP status requires a read-only, 16-axis ROS bridge.")
        self.telemetry, self.endpoint, self.names = telemetry, endpoint, tuple(names)
        if jog_profiles is not None and (set(jog_profiles) != set(self.names)
                                         or set(limits or {}) != set(self.names)):
            raise ValueError("Expected a calibrated profile table for every hardware axis.")
        self.jog_profiles, self.limits = jog_profiles, limits
        self.capture_root = capture_root
        self.capture = None
        self.jog = None
        self.lock = Lock()
        self.thread = self.ticket = self.lease = None
        self.page_until = 0
        self.closed = False
        self.end_stamp = None
        self.stop_reason = None
        self.info = {"phase": "idle", "active": False}
        self.last_state = self.last_beat = None
        if policy_trial and (jog_profiles is not None or not limits or not telemetry.preview):
            raise ValueError("Policy trials require a dedicated session with a policy and limits.")
        self.trial = PolicyTrial(self) if policy_trial else None

    def snapshot(self, ros):
        """Return receive ages, a single-use confirmation and post-release evidence."""
        with self.lock:
            now = monotonic()
            status = self.info.copy()
            ended = self.end_stamp is not None
            observed = (ended and not ros.get("stale", True) and ros.get("ownerStamp") is not None
                        and ros["ownerStamp"] > self.end_stamp)
            blocked = _blocked(ros, True)
            if self.closed or status["active"] or blocked:
                self.ticket = None
            elif self.ticket is None:
                self.ticket = secrets.token_hex(16)
            status.update(ticket=self.ticket, blocked=blocked and blocked["reason"],
                          blockDetail=blocked, observed=observed)
            for key, received in (("stateAge", self.last_state), ("beatAge", self.last_beat)):
                status[key] = None if received is None else round((now - received) * 1000)
            if self.jog:
                status["jog"] = self.jog.snapshot(self._jog_block(ros, now))
            if self.capture:
                status["capture"] = self.capture.snapshot()
            if self.trial:
                status["trial"] = self.trial.snapshot(ros, now)
                if not status["active"] and status["trial"]["blocked"]:
                    self.ticket = status["ticket"] = None
            return status

    def trial_request(self, body, begin):
        """Serialize hold requests with the UDP writer and session lease."""
        with self.lock:
            if not self.trial:
                raise ValueError("No trial session.")
            self.trial.request(body, begin)

    def stop_policy_capture(self, body):
        """Keep the decision and packet log open through the final disconnect."""
        with self.lock:
            if self.info["active"]:
                raise ValueError("End the UDP session before stopping policy capture.")
            self.telemetry.stop_capture(body)

    def start_capture(self, body):
        """Record from the next frame without changing ownership or starting motion."""
        with self.lock:
            if (self.trial or set(body) != {"lease", "note"} or not self.lease or body["lease"] != self.lease
                    or self.closed or self.stop_reason or monotonic() >= self.page_until
                    or self.info["phase"] != "streaming" or (self.jog and self.jog.active)
                    or (self.capture and not self.capture.done)):
                raise ValueError("Cannot start capture on this session.")
            self.capture = UdpCapture(self.capture_root, body["note"])
            return {"name": self.capture.name}

    def stop_capture(self, body):
        """Stop only the requested trial, leaving the motion session unchanged."""
        with self.lock:
            if (not self.lease or not self.capture or not self.capture.active
                    or body != {"lease": self.lease, "name": self.capture.name}):
                raise ValueError("No matching capture.")
            self.capture.stop("manual_stop")

    def review_capture(self, body):
        """Read saved data outside the lock used for motion and heartbeats."""
        with self.lock:
            writing = self.capture.name if self.capture and not self.capture.done else None
        return review(self.capture_root, body, writing)

    def _jog_block(self, ros, now):
        """Use UDP measurements for motion, and ROS for ownership and fault bits."""
        if (self.closed or self.stop_reason or not self.info["active"] or now >= self.page_until
                or self.info["phase"] != "streaming"):
            return issue("session", "session", self.info["phase"], "streaming")
        problem = _blocked(ros, False)
        if problem:
            return problem
        if ros.get("owner") != OWNER:
            return issue("ownership", "owner", ros.get("owner"), OWNER)
        if now - self.last_state > 0.05:
            return issue("feedback", "udp_age", round((now - self.last_state) * 1000, 2), 50, "ms")
        sensor = ros.get("sensor", ())
        if not ros.get("sensorComplete") or len(sensor) != len(self.names):
            return issue("telemetry", "motor_status", "unknown", "online")
        for name, row, status in zip(self.names, self.info["rows"], sensor, strict=True):
            if not status or len(status) != 3 or type(status[2]) is not int:
                return issue("telemetry", "motor_status", "unknown", "online", axis=name)
            if status[2] >> 1:
                return issue("sensor_status", "error_code", status[2] >> 1, 0, axis=name)
            if not status[2] & 1 or not row.enabled:
                return issue("sensor_status", "enabled", 0, 1, axis=name)
            problem = physical_fault(name, self.limits[name], *row[:3])
            if problem:
                return problem
        return None

    def pulse(self, body):
        """Accept only a fresh one-shot request from the page that opened this socket."""
        with self.lock:
            now = monotonic()
            if not self.jog or not self.lease or body.get("lease") != self.lease:
                raise ValueError("UDP jog is not eligible.")
            problem = self._jog_block(self.telemetry.state(), now)
            if problem:
                return {"queued": False, "detail": problem}
            params = {k: v for k, v in body.items() if k != "lease"}
            problem = self.jog.start(params, self.info["rows"], self.lights, now)
            if problem:
                return {"queued": False, "detail": problem}
            if self.capture and self.capture.active:
                self.capture.begin_jog(self.jog)
            return {"queued": True}

    def stop_pulse(self, body):
        """Allow a matching manual stop even if telemetry has become stale."""
        with self.lock:
            if not self.jog or set(body) != {"attempt"}:
                raise ValueError("No UDP jog configured.")
            self.jog.stop(body["attempt"])

    def start(self, body):
        """Consume a fresh confirmation and give only the initiating page a lease."""
        with self.lock:
            now = monotonic()
            if (self.closed or self.info["active"] or not self.ticket
                    or body != {"ticket": self.ticket, "confirm": True}
                    or body.get("confirm") is not True or _blocked(self.telemetry.state(), True)):
                raise ValueError("UDP handshake is not eligible.")
            if self.trial:
                self.trial.bind(self.telemetry.state())
            attempt, self.ticket = self.ticket, None
            self.info = dict(active=True, phase="pending", attempt=attempt, ack=None, rtt=None,
                             beats=0, states=0, rejected=0, disconnectSent=False, ownerSeen=False)
            self.jog = (UdpJog(self.names, self.jog_profiles, self.limits)
                        if self.jog_profiles is not None else None)
            self.last_state = self.last_beat = self.end_stamp = self.stop_reason = None
            self.lease = secrets.token_hex(16)
            self.page_until = now + PAGE_TIMEOUT
            self.thread = Thread(target=self._run, name="d1-udp-session", daemon=True)
            self.thread.start()
            return {"attempt": attempt, "lease": self.lease}

    def renew(self, body):
        """Extend only a live initiating page's lease, never reopen a session."""
        with self.lock:
            now = monotonic()
            if (not self.lease or self.stop_reason or now >= self.page_until
                    or body != {"lease": self.lease}):
                raise ValueError("Inactive UDP page lease.")
            self.page_until = now + PAGE_TIMEOUT

    def stop(self, body=None):
        """Stop this attempt even if ROS has gone stale or the ACK is pending."""
        with self.lock:
            if body is not None and (not self.info["active"] or body != {"attempt": self.info["attempt"]}):
                raise ValueError("No matching UDP session.")
            if self.info["active"]:
                self.stop_reason = "manual"

    def close(self):
        """Close the socket before draining any recording and releasing the ROS bridge."""
        with self.lock:
            self.closed = True
            self.stop_reason = "shutdown"
            thread = self.thread
        if thread:
            thread.join()
        if self.capture:
            self.capture.worker.join()

    def _guard(self, now, accepted):
        """Stop on page loss, stale feedback or a changed ROS control owner."""
        ros = self.telemetry.state()
        if self.stop_reason:
            return self.stop_reason
        problem = _blocked(ros, False)
        if now >= self.page_until and not problem:
            age = now - self.page_until + PAGE_TIMEOUT
            problem = issue("page_timeout", "page_age", round(age, 3), PAGE_TIMEOUT, "s")
        if not problem:
            if ros["owner"] == OWNER:
                self.info["ownerSeen"] = True
            elif self.info["ownerSeen"] or ros["owner"] not in ("", "robot_remote"):
                problem = issue("owner_lost", "owner", ros["owner"], OWNER)
            elif accepted is not None and now - accepted > 3:
                problem = issue("owner_missing", "owner_wait", round(now - accepted, 3), 3, "s")
        if problem:
            self.info["detail"] = problem
            return problem["reason"]
        return None

    def _receive(self, data, now, started):
        """Decode only a matching ACK, an owner-loss notice or ordered feedback."""
        try:
            frame = Frame.unpack(data)
            if frame.kind == Kind.CONTROL_LOST:
                return "lost"
            if self.info["ack"] is None:
                if frame.kind != Kind.ACK or frame.seq != 1:
                    raise ValueError("Expected a matching handshake ACK.")
                self.info.update(ack=frame.payload[0], rtt=round((now - started) * 1000, 1))
                if frame.payload[0] != Ack.OK:
                    return "denied"
                self.info["phase"] = "accepted"
                return None
            if frame.kind != Kind.STATE:
                raise ValueError("Unexpected session frame.")
            previous = self.info.get("seq")
            if previous is not None and not 0 < ((frame.seq - previous) & 0xFFFFFFFF) < 0x80000000:
                raise ValueError("Duplicate or old state.")
            sample = State.unpack(frame.payload)
            rows = [sample.axes[name] for name in self.names]
            self.lights = sample.lights
            if self.jog:
                self.jog.observe(rows)
            if self.trial:
                self.trial.observe(rows)
            self.info.update(phase="streaming", seq=frame.seq, stamp=str(sample.stamp),
                             states=self.info["states"] + 1, rows=rows)
            self.last_state = now
        except ValueError:
            self.info["rejected"] += 1
        return None

    def _send(self, sock, frame, *, release=False):
        """Record a datagram only after the local socket accepts it."""
        data = frame.pack()
        sock.send(data)
        if self.trial:
            motion = frame.kind == Kind.COMMAND
            self.trial.capture.packet(data, self.trial.mode, tx=True,
                                      decision=self.trial.stamp if motion else None,
                                      feedback=self.info.get("seq") if motion else None)
        if self.capture and self.capture.active:
            self.capture.packet(data, tx=True, release=release)

    def _run(self):
        """Serialize handshake, heartbeat, motion and disconnect on one socket."""
        sock = None
        reason = "network"
        started = accepted = None
        seq = 1
        sent = False
        try:
            sock = socket(AF_INET, SOCK_DGRAM)
            sock.connect(self.endpoint)
            sock.setblocking(False)
            with self.lock:
                ros = self.telemetry.state()
                blocked = _blocked(ros, True)
                if self.trial and not self.stop_reason and not blocked:
                    failure = self.trial.preflight(ros)
                    if failure or self.trial.capture is not self.telemetry.capture:
                        reason = failure or "capture"
                        return
                if self.stop_reason or blocked:
                    self.info["detail"] = blocked
                    reason = self.stop_reason or blocked["reason"]
                    return
                started = monotonic()
                self._send(sock, Frame(Kind.HANDSHAKE, seq, int(started * 1000), HANDSHAKE))
            next_check = next_beat = started
            while True:
                with self.lock:
                    now = monotonic()
                    if self.stop_reason:
                        reason = self.stop_reason
                        break
                    due = self.jog and self.jog.active and now >= self.jog.next_send
                    if now >= next_check or due:
                        blocked = self._guard(now, accepted)
                        if blocked:
                            reason = blocked
                            break
                        next_check = now + 0.02
                    if accepted is None:
                        if now - started > 2:
                            reason = "ack_timeout"
                            age = round(now - started, 3)
                            self.info["detail"] = issue(reason, "ack_age", age, 2, "s")
                            break
                    elif now - (self.last_state or accepted) > 0.3:
                        reason = "state_timeout"
                        age = now - (self.last_state or accepted)
                        self.info["detail"] = issue(reason, "udp_age", round(age * 1000, 1), 300, "ms")
                        break
                    elif due:
                        blocked = self._jog_block(self.telemetry.state(), now)
                        if blocked:
                            self.jog.interrupt(blocked["reason"], blocked)
                        payload = self.jog.payload(now)
                        if payload is not None:
                            seq = (seq + 1) & 0xFFFFFFFF
                            self._send(sock, Frame(Kind.COMMAND, seq, int(now * 1000), payload),
                                       release=self.jog.ending is not None)
                            self.jog.sent(now)
                        if not self.jog.active and self.capture and self.capture.active:
                            self.capture.end_jog(self.jog)
                    if self.trial:
                        failure, payload = self.trial.tick(now)
                        if failure:
                            reason = failure
                            break
                        if payload is not None:
                            seq = (seq + 1) & 0xFFFFFFFF
                            self._send(sock, Frame(Kind.COMMAND, seq, int(monotonic() * 1000), payload))
                            self.trial.sent(seq)
                    if accepted is not None and now >= next_beat:
                        seq = (seq + 1) & 0xFFFFFFFF
                        self._send(sock, Frame(Kind.HEARTBEAT, seq, int(now * 1000)))
                        self.last_beat = now
                        self.info["beats"] += 1
                        next_beat = now + HEARTBEAT
                if not select([sock], [], [], 0.01)[0]:
                    continue
                data = sock.recv(HEADER.size + MAX_PAYLOAD + 1)
                received = monotonic_ns()
                now = received / 1e9
                with self.lock:
                    rejected = self.info["rejected"]
                    outcome = self._receive(data, now, started)
                    if self.trial:
                        self.trial.capture.packet(data, self.trial.mode, stamp=received,
                                                  accepted=rejected == self.info["rejected"])
                    if self.capture and self.capture.active:
                        self.capture.packet(data, accepted=rejected == self.info["rejected"],
                                            stamp=received)
                    if outcome:
                        reason = outcome
                        break
                    if accepted is None and self.info["ack"] == Ack.OK:
                        accepted = next_beat = now
        except (OSError, ValueError):
            reason = "network"
        finally:
            if sock is not None:
                with self.lock:
                    self.stop_reason = reason
                    if self.jog and self.jog.active:
                        self.jog.interrupt(reason, self.info.get("detail"))
                        ros = self.telemetry.state()
                        if (self.jog.status["count"] and reason in ("manual", "shutdown", "page_timeout")
                                and ros.get("owner") == OWNER and not _blocked(ros, False)):
                            try:
                                seq = (seq + 1) & 0xFFFFFFFF
                                payload = self.jog.passive.pack()
                                self._send(sock, Frame(Kind.COMMAND, seq, int(monotonic() * 1000),
                                                       payload), release=True)
                                self.jog.sent(monotonic())
                            except OSError:
                                pass
                        self.jog.abandon(reason)
                        if self.capture and self.capture.active:
                            self.capture.end_jog(self.jog)
                    if started is not None and reason not in ("denied", "lost"):
                        try:
                            self._send(sock, Frame(Kind.DISCONNECT, (seq + 1) & 0xFFFFFFFF,
                                                   int(monotonic() * 1000)))
                            sent = True
                        except OSError:
                            pass
                    if self.capture:
                        self.capture.stop(reason)
                sock.close()
            with self.lock:
                if self.trial:
                    self.trial.finish(reason)
                self.end_stamp = self.telemetry.state().get("ownerStamp") or 0
                self.lease = None
                self.info.update(active=False, phase=reason, disconnectSent=sent)
