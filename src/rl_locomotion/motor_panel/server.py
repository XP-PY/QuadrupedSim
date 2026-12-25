"""Loopback-only motor dashboard with separate read and simulation endpoints."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import secrets
import subprocess
import threading
from time import monotonic

from . import policy_capture
from .joint_drive import JOG_LIMITS
from .model import Bench
from .policy_trial import MODES
from .udp_capture import CAPTURE_ROOT, review
from .udp_jog import hardware_limits
from .udp_session import UdpSession

WEB = Path(__file__).parent / "web"


class Panel:
    """Own a simulation and a separate RK telemetry and permission bridge."""

    def __init__(self, model, telemetry=None, stop_command=None, *, udp_endpoint=None, udp_jog=False,
                 policy_trial=False):
        """Initialize the bench and load only allowlisted, local browser assets."""
        self.model = model
        self.telemetry = telemetry
        preview = getattr(telemetry, "preview", None)
        if policy_trial and (not preview or not udp_endpoint or udp_jog):
            raise ValueError("Policy trial requires a dedicated UDP session and checkpoint.")
        if preview and ((udp_endpoint and not policy_trial) or stop_command or telemetry.allow_control or telemetry.topics):
            raise ValueError("Policy preview cannot share a hardware control session.")
        if udp_jog and not udp_endpoint:
            raise ValueError("UDP motion requires a configured session.")
        profiles = {axis["name"]: axis["profiles"] for axis in model.axes} if udp_jog else None
        limits = (hardware_limits(model.axes, model.mapping, model.motors.udp_position_limits)
                  if udp_jog or policy_trial else None)
        self.udp = (UdpSession(telemetry, udp_endpoint, model.names, jog_profiles=profiles, limits=limits,
                               policy_trial=policy_trial)
                    if udp_endpoint else None)
        self.stop_command = stop_command
        self.stop_lock = threading.Lock()
        self.lock = threading.Lock()
        self.bench = Bench(model)
        self.closed = threading.Event()
        self.token = secrets.token_urlsafe(24)
        self.nonce = secrets.token_urlsafe(18)
        self.config = {
            "live": telemetry is not None, "stop": stop_command is not None, "token": self.token,
            "allowControl": bool(telemetry and telemetry.allow_control),
            "udpPeer": "%s:%d" % udp_endpoint if udp_endpoint else None,
            "udpJog": udp_jog, "udpLimits": limits,
            "jointTopics": telemetry.topics if telemetry else None, "jogLimits": JOG_LIMITS,
            "mapping": model.mapping is not None, "axes": model.axes, "parts": model.parts,
            "preview": preview.config if preview else None,
            "policyTrial": MODES if policy_trial else None,
        }
        three = WEB / "node_modules/three"
        self.assets = {
            "/": ("text/html; charset=utf-8",
                  (WEB / "index.html").read_bytes().replace(b"d1imports", self.nonce.encode())),
            "/panel.css": ("text/css", (WEB / "panel.css").read_bytes()),
            "/panel.js": ("text/javascript", (WEB / "panel.js").read_bytes()),
            "/preview.js": ("text/javascript", (WEB / "preview.js").read_bytes()),
            "/trial.js": ("text/javascript", (WEB / "trial.js").read_bytes()),
            "/control.js": ("text/javascript", (WEB / "control.js").read_bytes()),
            "/drive.js": ("text/javascript", (WEB / "drive.js").read_bytes()),
            "/udp.js": ("text/javascript", (WEB / "udp.js").read_bytes()),
            "/capture.js": ("text/javascript", (WEB / "capture.js").read_bytes()),
            "/viewer.js": ("text/javascript", (WEB / "viewer.js").read_bytes()),
            "/geometry": ("application/octet-stream", model.geometry),
        }
        for path in ("build/three.module.min.js", "build/three.core.min.js",
                     "examples/jsm/controls/OrbitControls.js"):
            self.assets["/" + Path(path).name] = ("text/javascript", (three / path).read_bytes())
        self.worker = threading.Thread(target=self._step, daemon=True)
        self.worker.start()

    def _step(self):
        """Advance in simulation time without depending on browser poll rate."""
        dt = self.model.model.opt.timestep
        previous = monotonic()
        while not self.closed.wait(0.005):
            with self.lock:
                now = monotonic()
                if self.bench.active is None:
                    previous = now
                    continue
                count = int((now - previous) / dt)
                try:
                    self.bench.advance(min(count, 50))
                except (OSError, ValueError):
                    self.bench.halt()
                previous += count * dt

    def close(self):
        """Stop the simulation worker before closing the RK bridge."""
        self.closed.set()
        if self.udp:
            self.udp.close()
        self.worker.join()
        with self.lock:
            self.bench.release()
        if self.telemetry:
            self.telemetry.close()

    def state(self, source):
        """Compute forward kinematics using the explicitly requested data source."""
        with self.lock:
            if source == "sim":
                state = self.bench.state()
            elif self.telemetry and (source in ("raw", "mapped")
                                     or (source == "preview" and self.config["preview"])):
                state = self.telemetry.state()
                if source != "preview":
                    state.pop("prediction", None)
                if self.udp:
                    state["udp"] = self.udp.snapshot(state)
            else:
                raise ValueError("Unknown source.")
            if self.config["preview"]:
                state["policyCapture"] = self.telemetry.capture_status()
            if "q" in state:
                state["pose"] = self.model.pose(state["q"], mapped=source in ("mapped", "preview"))
                if source == "preview" and not state["stale"]:
                    self._preview_pose(state)
            return state

    def _preview_pose(self, state):
        """Keep measured leg angles and wheel speeds available during IMU loss."""
        angles = state["pose"]["angles"]
        measured = angles.copy()
        for i in self.model.motors.wheels:
            measured[i] = self.model.mapping[0, i] * state["v"][i]
        state["measured"] = measured
        prediction = state.get("prediction")
        if prediction and prediction["status"] == "ok":
            # Wheel velocity targets do not define a new phase.
            target = angles.copy()
            for i in self.model.motors.legs:
                target[i] = prediction["targets"][i]
            state["targetPose"] = self.model.pose(target)

    def action(self, path, body):
        """Route local recording separately from UDP, ROS and simulation actions."""
        if path == "/api/policy/capture/review":
            status = self.telemetry.capture_status() if self.config["preview"] else None
            writing = status["name"] if status and status["phase"] not in ("saved", "error") else None
            if body and body.get("axis") not in self.model.names:
                raise ValueError("Unknown axis.")
            return policy_capture.review(policy_capture.CAPTURE_ROOT, body, writing)
        if self.config["preview"]:
            if path == "/api/policy/capture/start":
                return self.telemetry.start_capture(body)
            if path == "/api/policy/capture/stop":
                if self.config["policyTrial"]:
                    self.udp.stop_policy_capture(body)
                else:
                    self.telemetry.stop_capture(body)
                return {"queued": True}
        if self.config["policyTrial"] and path in ("/api/policy/trial/start", "/api/policy/trial/hold"):
            self.udp.trial_request(body, path.endswith("/start"))
            return {"queued": True}
        if path == "/api/udp/capture/review":
            return self.udp.review_capture(body) if self.udp else review(CAPTURE_ROOT, body)
        if self.udp:
            if path == "/api/udp/start":
                return self.udp.start(body)
            if path == "/api/udp/renew":
                self.udp.renew(body)
                return {"ok": True}
            if path == "/api/udp/disconnect":
                self.udp.stop(body)
                return {"queued": True}
            if path == "/api/udp/jog":
                return self.udp.pulse(body)
            if path == "/api/udp/jog_stop":
                self.udp.stop_pulse(body)
                return {"queued": True}
            if path == "/api/udp/capture/start":
                return self.udp.start_capture(body)
            if path == "/api/udp/capture/stop":
                self.udp.stop_capture(body)
                return {"queued": True}
        if path in ("/api/live/apply", "/api/live/cancel", "/api/live/set_enable",
                    "/api/live/jog", "/api/live/jog_stop") and self.telemetry:
            self.telemetry.control(path.rsplit("/", 1)[1], body)
            return {"queued": True}
        if path == "/api/live/stop" and not body and self.stop_command:
            if self.udp:
                self.udp.stop()
            if not self.stop_lock.acquire(blocking=False):
                raise ValueError("Stop already pending.")
            try:
                result = subprocess.run(self.stop_command, timeout=2.5, check=False)
                return {"ack": result.returncode == 0}
            except (OSError, subprocess.TimeoutExpired):
                return {"ack": False}
            finally:
                self.stop_lock.release()
        with self.lock:
            if path == "/api/sim/send":
                self.bench.start(body)
            elif path == "/api/sim/jog":
                self.bench.jog(body)
            elif path == "/api/sim/jog_stop" and not body:
                self.bench.stop_jog()
            elif path == "/api/sim/acquire" and not body:
                self.bench.acquire()
            elif path == "/api/sim/loopback" and not body:
                self.bench.acquire(loopback=True)
            elif path == "/api/sim/release" and not body:
                self.bench.release()
            elif path == "/api/sim/stop" and not body:
                self.bench.halt()
            elif path == "/api/sim/reset" and not body:
                self.bench.reset()
            else:
                raise ValueError("Unsupported operation.")
        return {"ok": True}


class Server(ThreadingHTTPServer):
    """Bind to IPv4 loopback so a remote browser must use a local port forward."""

    def __init__(self, port, panel):
        """Associate the HTTP handlers with their shared panel state."""
        self.panel = panel
        super().__init__(("127.0.0.1", port), Handler)


class Handler(BaseHTTPRequestHandler):
    """Serve a small fixed set of endpoints, with no file or shell access."""

    def log_message(self, format, *args):
        """Avoid logging continuous telemetry polls."""
        if args and str(args[0]).startswith("POST") and self.path not in ("/api/udp/renew", "/api/policy/trial/hold"):
            super().log_message(format, *args)

    def _reply(self, status, value, mime="application/json"):
        """Encode small finite JSON responses or return a static byte buffer."""
        data = value if isinstance(value, bytes) else json.dumps(value, allow_nan=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; img-src 'self' data:; "
            f"script-src 'self' 'nonce-{self.server.panel.nonce}'; "
            "style-src 'self' 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'",
        )
        self.end_headers()
        try:
            self.wfile.write(data)
        except (ConnectionResetError, BrokenPipeError):
            pass

    def _local(self):
        """Reject rebinding attempts while allowing an alternate forwarded port."""
        host, _, port = self.headers.get("Host", "").partition(":")
        return host in ("127.0.0.1", "localhost") and (not port or port.isdigit())

    def do_GET(self):
        """Read configuration, immutable model assets or one source of state."""
        panel = self.server.panel
        if not self._local():
            return self._reply(403, {})
        if self.path in panel.assets:
            mime, data = panel.assets[self.path]
            return self._reply(200, data, mime)
        if self.path == "/api/config":
            return self._reply(200, panel.config)
        if self.path in ("/api/state/raw", "/api/state/sim", "/api/state/mapped", "/api/state/preview"):
            try:
                return self._reply(200, panel.state(self.path.split("/")[-1]))
            except ValueError:
                return self._reply(409, {})
        self._reply(404, {})

    def do_POST(self):
        """Reject cross-origin, oversized, malformed and unrecognized actions."""
        panel = self.server.panel
        if (not self._local() or self.headers.get("Origin") != "http://" + self.headers["Host"]
                or self.headers.get("X-Panel-Token") != panel.token
                or self.headers.get_content_type() != "application/json"):
            return self._reply(403, {})
        try:
            size = int(self.headers.get("Content-Length", "-1"))
            if not 0 < size <= 2048:
                return self._reply(400, {})
            body = json.loads(self.rfile.read(size))
            if not isinstance(body, dict):
                return self._reply(400, {})
            result = panel.action(self.path, body)
        except (TypeError, ValueError, OverflowError, RecursionError, OSError):
            return self._reply(409, {})
        self._reply(200, result)
