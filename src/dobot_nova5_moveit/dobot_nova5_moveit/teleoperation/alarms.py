"""Read controller alarm details and isolate manual recovery from motion sessions."""

from contextlib import closing
from http.client import HTTPConnection, HTTPException
import json
from threading import Thread
import time

from .dashboard import AlarmChannel
from .guard import STILL_SPEED
from .payload import bare_arm_conflict
from .mapping import CLEAR

BUTTON_ESTOP = 1537
CLEAR_RECHECK_TIMEOUT = 1.0


def read_alarm(address):
    """Return a display title and the complete timestamped alarm snapshot.

    ClearError affects every active alarm. Preserve every field for comparison
    after the operator gesture, including details omitted from the display.
    """
    with closing(HTTPConnection(address, 22000, timeout=.5)) as conn:
        conn.request("GET", "/protocol/getAlarm")
        response = conn.getresponse()
        raw = response.read(32769)
        if response.status != 200 or len(raw) > 32768:
            raise ValueError("Invalid controller alarm response.")
    data = json.loads(raw)
    entries = data.get("errMsg") if isinstance(data, dict) else None
    if not isinstance(entries, list) or not entries:
        return "", None
    titles = []
    for entry in entries:
        if not isinstance(entry, dict) or type(entry.get("id")) is not int:
            return "", None
        description = entry.get("description")
        if not isinstance(description, str) or not description.strip() or not description.isprintable():
            return "", None
        title = description.split(",目标点位")[0].strip()[:96]
        stamp = entry.get("timestamp")
        dated = all(isinstance(entry.get(k), str) and entry[k].strip() for k in ("date", "time"))
        if not dated and not (type(stamp) is int and stamp > 0):
            return title, None
        titles.append(f"{entry['id']} · {title}")
    if len(entries) == 1:
        return title, entries[0]
    return f"共 {len(entries)} 条 · " + " / ".join(titles), tuple(entries)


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


def _at_rest(frame):
    """Require inactive drives or a stationary arm with no collision or bare-arm conflict."""
    return (frame.inactive and not frame.collision and not bare_arm_conflict(frame)
            and frame.tcp is not None and max(map(abs, frame.velocity)) <= STILL_SPEED)


def stationary(frame):
    """Require both physical rest and an unpaused queue before sending a command."""
    return _at_rest(frame) and not frame.paused


class AlarmRecovery:
    """Handle one alarm snapshot without retaining motion authority or reusing a held chord."""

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
    def requires_disabled(self):
        """Preserve the enabled recovery path only for a single known planning error."""
        alarm = self.identity[0] if self.identity else None
        if not isinstance(alarm, dict) or alarm.get("id") == BUTTON_ESTOP:
            return True
        reason = alarm["description"].split(",目标点位")[0]
        return (alarm.get("mode") != "算法错误" or "规划" not in reason
                or any(word in reason for word in ("急停", "碰撞", "安全", "防护")))

    def _drop_channel(self):
        """Discard the connection and require another alarm lookup on reconnect."""
        if self.channel is not None:
            self.channel.close()
            self.channel = None
        self.confirmed = -float("inf")

    def reset(self):
        """Drop any connection, quiet interval and pending operator authorization."""
        self._drop_channel()
        self.actions.reset()
        self.quiet = None
        self.ready_until = -float("inf")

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
        if not frame.safety_stops_released:
            self.reset()
            return "CHECK SAFETY"
        if frame.enabled and self.requires_disabled:
            self.reset()
            return "ALARM ONSITE"
        if not _at_rest(frame):
            self.reset()
            return "ALARM WAIT"
        fresh = self.actions.last is not None and 0 <= now-self.actions.last < self.actions.timeout
        holding = fresh and self.actions.hold == CLEAR
        if holding and now-self.actions.since >= self.actions.holds[CLEAR] + CLEAR_RECHECK_TIMEOUT:
            self.reset()
            return "ALARM RELEASE"

        # Preserve a button release or Menu prefix briefly after READY.
        # Once L3 joins Menu, only the uninterrupted chord may continue.
        if holding:
            self.ready_until = -float("inf")
        # Restart the queue check independently, including during the final GET.
        if frame.paused:
            self._drop_channel()
            self.quiet = None
        elif self.quiet is None:
            self.quiet = received
        if self.quiet is None or received-self.quiet < .3:
            if holding:
                return "ALARM STABILIZING"
            if not fresh or now >= self.ready_until:
                self.actions.reset()
            return "ALARM WAIT"
        if not holding:
            if self.channel is not None:
                self.reset()
            if fresh and self.actions.ready:
                self.ready_until = now + CLEAR_RECHECK_TIMEOUT
                return "ALARM READY"
            return "ALARM RELEASE"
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
        if self.requires_disabled and (frame.enabled or not frame.safety_stops_released or frame.collision):
            return "CLEAR FAILED"
        if frame.error or frame.mode == 9:
            return "CLEAR FAILED" if self.quiet is not None else "CLEARING"
        if frame.mode == 4 and not frame.enabled:
            return ""
        if (frame.mode != 5 or not frame.enabled or not self.identity[1] or frame.collision
                or not frame.inactive or bare_arm_conflict(frame) or frame.tcp is None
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
