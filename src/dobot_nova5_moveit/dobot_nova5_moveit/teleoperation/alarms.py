"""Read controller alarm details and isolate manual recovery from motion sessions."""

from contextlib import closing
from http.client import HTTPConnection, HTTPException
import json
from threading import Thread
import time

from .dashboard import AlarmChannel
from .guard import STILL_SPEED
from .mapping import CLEAR

BUTTON_ESTOP = 1537


def read_alarm(address):
    """Identify a single planning alarm or the known physical stop button alarm.

    Use only the GET portion of the SDK's GetError helper. Its language POST
    would modify the controller. The numeric ID alone does not identify the cause.
    """
    with closing(HTTPConnection(address, 22000, timeout=.5)) as conn:
        conn.request("GET", "/protocol/getAlarm")
        response = conn.getresponse()
        raw = response.read(32769)
        if response.status != 200 or len(raw) > 32768:
            raise ValueError("Invalid controller alarm response.")
    data = json.loads(raw)
    entries = data.get("errMsg") if isinstance(data, dict) else None
    if not isinstance(entries, list) or not entries or not isinstance(entries[0], dict):
        return "", None
    first = entries[0]
    description = first.get("description")
    if not isinstance(description, str) or not description.isprintable():
        return "", None
    reason = description.split(",目标点位")[0].strip()
    title = reason[:96]
    if len(entries) != 1:
        return f"共 {len(entries)} 条 · {title}", None
    # ClearError acts on all alarms, including potentially unrelated safety faults.
    # Check the raw description for 1537, without stripping any extra context.
    stamp = first.get("timestamp") or (first.get("date") and first.get("time"))
    if not stamp:
        return title, None
    if first.get("id") == BUTTON_ESTOP:
        if (type(first["id"]) is int and first.get("mode") == "安全控制器错误"
                and description == "急停按钮被拍下"):
            return title, first
        return title, None
    if (first.get("mode") != "算法错误" or "规划" not in reason
            or any(word in reason for word in ("急停", "碰撞", "安全", "防护"))):
        return title, None
    return title, first


class AlarmReader:
    """Poll a bounded read-only endpoint off the control loop during one incident."""

    def __init__(self, address):
        """Start with no usable result and no running request."""
        self.address = address
        self.thread = None
        self.started = -float("inf")
        self.result = (-float("inf"), "", None)

    def _fetch(self, started):
        """Publish one complete snapshot, invalidating stale data on HTTP failures."""
        try:
            text, identity = read_alarm(self.address)
        except (HTTPException, OSError, ValueError, RecursionError):
            text, identity = "", None
        self.result = (started, text, identity)

    def poll(self, now, after):
        """Refresh periodically and require another GET after the completed hold."""
        if ((now-self.started >= .75 or self.started < after)
                and (self.thread is None or not self.thread.is_alive())):
            self.started = now
            self.thread = Thread(target=self._fetch, args=(now,), daemon=True)
            self.thread.start()
        stamp, text, identity = self.result
        if now-stamp > 1.5:
            return "", None, False
        return text, identity, stamp >= after


def stationary(frame):
    """Require an inactive, unloaded controller and low measured speed on every axis."""
    return (frame.inactive and not frame.collision and not frame.paused and frame.unloaded
            and frame.tcp is not None and max(map(abs, frame.velocity)) <= STILL_SPEED)


class AlarmRecovery:
    """Handle one alarm without retaining motion authority or reusing a held chord."""

    def __init__(self, address, actions):
        """Discard gestures entered before the controller alarm became visible."""
        self.address = address
        self.actions = actions
        self.reader = AlarmReader(address)
        self.channel = None
        self.identity = None
        self.text = ""
        self.sent = None
        self.reset()

    @property
    def button_estop(self):
        """Return whether the current request concerns the latched physical button alarm."""
        alarm = self.identity[0] if self.identity else None
        return alarm is not None and alarm.get("id") == BUTTON_ESTOP

    def reset(self):
        """Drop any connection, quiet interval and pending operator authorization."""
        if self.channel is not None:
            self.channel.close()
            self.channel = None
        self.actions.reset()
        self.confirmed = -float("inf")
        self.quiet = None

    def update(self, now, received, frame, check):
        """Advance a deliberate clear and optional disable, or return to fault handling.

        Args:
            now: Current monotonic time in seconds.
            received: Arrival time of this feedback sample in seconds.
            frame: Fresh sample from the same uninterrupted feedback stream.
            check: Final check of the live ROS sources and latest physical feedback.

        Returns:
            A window state, or an empty string when the transaction is over.
        """
        if self.sent is not None:
            return self._verify(now, received, frame, check)
        if not (frame.error or frame.mode == 9):
            return ""
        self.text, alarm, current = self.reader.poll(now, self.confirmed)
        identity = (alarm, frame.enabled)
        if self.identity != identity:
            self.reset()
            self.identity = identity
        if not alarm or frame.mode != 9 or not frame.error or frame.collision:
            self.reset()
            return "ALARM ONSITE" if self.text else "ALARM DETAILS"
        if self.button_estop:
            if frame.enabled:
                self.reset()
                return "ALARM ONSITE"
            if not frame.safety_stops_released:
                self.reset()
                return "CHECK SAFETY"
        if not stationary(frame):
            self.reset()
            return "ALARM WAIT"
        if self.quiet is None:
            self.quiet = received
        if received-self.quiet < .3:
            self.actions.reset()
            return "ALARM WAIT"
        fresh = self.actions.last is not None and 0 <= now-self.actions.last < self.actions.timeout
        if not fresh or self.actions.hold != CLEAR:
            if self.channel is not None:
                self.reset()
            return "ALARM READY" if fresh and self.actions.ready else "ALARM RELEASE"
        if not self.actions.done:
            return "HOLD MENU+L3"
        if self.channel is None:
            self.channel = AlarmChannel(self.address)
            # Connecting can block. Require a fresh alarm read, input and
            # feedback after connection establishment before sending anything.
            self.confirmed = time.monotonic()
            return "ALARM CHECK"
        if not current or received <= self.confirmed or self.actions.last <= self.confirmed:
            return "ALARM CHECK"
        check(frame)
        self.actions.reset()
        self.channel.clear_error()
        self.sent = time.monotonic()
        self.quiet = None
        return "CLEARING"

    def _verify(self, now, received, frame, check):
        """Verify the acknowledgement using fresh feedback before an optional disable."""
        if now-self.sent > 2.:
            return "CLEAR FAILED"
        if received <= self.sent:
            return "CLEARING"
        if self.button_estop and (frame.enabled or not frame.safety_stops_released or frame.collision):
            return "CLEAR FAILED"
        if frame.error or frame.mode == 9:
            return "CLEAR FAILED" if self.quiet is not None else "CLEARING"
        if frame.mode == 4 and not frame.enabled:
            return ""
        if (frame.mode != 5 or not frame.enabled or not self.identity[1] or frame.collision
                or not frame.inactive or not frame.unloaded or frame.tcp is None
                or max(map(abs, frame.velocity)) > STILL_SPEED):
            return "CLEAR FAILED"
        if frame.paused:
            self.quiet = None
            return "CLEARING"
        if self.quiet is None:
            self.quiet = received
        if received-self.quiet < .3:
            return "CLEARING"
        check(frame)
        self.channel.disable_after_clear()
        return "DISABLE REQUEST"
