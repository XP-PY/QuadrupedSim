"""Select two CTAG2F120D presets with an Xbox while the arm stays disabled."""

from collections import deque
import math
import time

from .dashboard import Dashboard, Rejected
from .guard import FEEDBACK_TIMEOUT, STILL_SPEED
from .mapping import B, EXIT, LB, REQUEST, GamepadActions, Teleop, valid_sample


class GripperChannel(Dashboard):
    """Limit the V4 command socket to one TCP request and explicit DO1 writes."""

    def __init__(self, address):
        """Open the bounded SDK transport without acquiring robot motion authority."""
        super().__init__(address)
        self.authorized = False

    def _exchange(self, command):
        """Forbid arm commands, timed pulses, other outputs and automatic retries."""
        if not self.authorized and command == "RequestControl()":
            self._call(command, 2.)
            self.authorized = True
        elif self.authorized and command in ("DOInstant(1,0)", "DOInstant(1,1)"):
            self._call(command, .5)
        else:
            raise Rejected("Command outside the gripper test interface.")

    def select(self, value):
        """Change only DO1, leaving DO2 and all other cabinet outputs untouched."""
        self._api.DOInstant(1, value)


def inhibit(frame):
    """Return the first reason this sample cannot authorize a preset change."""
    if frame.error or frame.collision or not frame.safety_stops_released:
        return "alarm"
    if (frame.mode != 4 or frame.enabled or not frame.inactive or frame.paused
            or max(map(abs, frame.velocity)) > STILL_SPEED):
        return "arm"
    if frame.digital_outputs & 2:
        return "do2"
    return ""


class GripperSession:
    """Consume fresh pad edges and confirm DO changes independently of DI semantics."""

    def __init__(self, settings, address, *, channel=GripperChannel, clock=time.monotonic):
        """Start with no command connection and no assumed I/O levels."""
        self.pad = Teleop(settings)
        self.timeout = settings["input_timeout_s"]
        self.actions = GamepadActions(settings["deadzone"], self.timeout)
        self.exit_keys = GamepadActions(settings["deadzone"], self.timeout)
        self.address, self.channel, self.clock = address, channel, clock
        self.events = deque(maxlen=8)
        self.frame = self.link = self.pending = self.io = None
        self.epoch = self.expected = None
        self.last_pad = self.ignore_until = -math.inf
        self.buttons = (False, 0., 0.)
        self.sticks_centered = False
        self.block = "feedback"
        self.fault = ""
        self.stopping = False

    def event(self, kind, value=""):
        """Record only observations and actual transactions, never estimated positions."""
        self.events.appendleft((time.strftime("%H:%M:%S"), kind, value))

    def disconnect(self, fault=""):
        """Revoke writes without resetting a latched output or moving the gripper."""
        if self.link:
            self.link.close()
            self.link = None
            self.event("disconnect", fault)
        self.expected = self.pending = None
        self.actions.reset()
        self.pad.invalidate()
        if fault:
            self.fault = fault

    def observe(self, sample):
        """Monitor fresh feedback even when no gamepad messages arrive.

        Args:
            sample: Reader epoch, monotonic receipt time and latest V4 frame, or None.
                The reader advances its epoch on any gap or unsafe frame.
        """
        now = self.clock()
        fresh = sample is not None and 0 <= now - sample[1] < FEEDBACK_TIMEOUT
        self.frame = sample[2] if fresh else None
        self.block = inhibit(self.frame) if fresh else "feedback"
        if self.block or self.epoch != sample[0]:
            self.disconnect()
            self.epoch = sample[0] if fresh else None
        if not fresh:
            self.io = None
        else:
            di, do = self.frame.digital_inputs, self.frame.digital_outputs
            io = (di & 1, (di >> 1) & 1, do & 1, (do >> 1) & 1)
            if io != self.io:
                self.io = io
                self.event("io", io)
            if self.pending is not None:
                target, sent_at = self.pending
                if sample[1] > sent_at and io[2] == target:
                    self.pending = None
                    self.expected = target
                    self.event("readback", target)
                elif now - sent_at > .5:
                    self.disconnect("unconfirmed")
            elif self.expected is not None and io[2] != self.expected:
                self.disconnect("changed")
        if now - max(self.last_pad, self.ignore_until) >= self.timeout:
            self.disconnect()

    def _transaction(self, target=None):
        """Consume one gesture and reject all inputs queued during its acknowledgement."""
        try:
            if target is None:
                self.link = self.channel(self.address)
                self.link.request_control()
                self.fault = ""
                self.expected = self.io[2]
                self.event("control")
            elif self.io[2] == target:
                self.event("unchanged", target)
                return
            else:
                self.event("request", target)
                self.link.select(target)
                self.pending = (target, self.clock())
                self.event("ack", target)
        except (OSError, Rejected) as error:
            self.event("error", str(error)[:160])
            self.disconnect("rejected" if isinstance(error, Rejected) else "unknown")
        finally:
            self.ignore_until = self.clock()
            self.actions.reset()
            self.pad.invalidate()

    def receive(self, axes, buttons, stamp, sample, single_source=True):
        """Apply one fresh Xbox sample, requiring neutral release after each selection.

        Args:
            axes: Six SDL axes in game_controller_node order.
            buttons: SDL buttons after applying the repository's Bluetooth mapping.
            stamp: Monotonic source time corrected for ROS transport latency.
            sample: Most recent feedback tuple accepted by observe.
            single_source: Whether exactly one local controller publishes this topic.
        """
        self.observe(sample)
        if (not single_source or not valid_sample(axes, buttons)
                or not 0 <= self.clock() - stamp < self.timeout):
            self.disconnect()
            self.last_pad = -math.inf
            self.exit_keys.reset()
            return
        if stamp <= max(self.ignore_until, self.last_pad):
            return
        self.last_pad = stamp
        self.buttons = (bool(buttons[LB]), abs(axes[4]), abs(axes[5]))
        self.sticks_centered = max(map(abs, axes[:4])) <= self.pad.settings["deadzone"]
        if self.exit_keys.receive(axes, buttons, stamp) == EXIT:
            self.stopping = True
        if self.block or buttons[B] or self.stopping:
            self.disconnect()
            return
        if not self.link:
            self.actions.receive(axes, buttons, stamp)
            if self.actions.hold == REQUEST and self.actions.done:
                self._transaction()
            return
        if self.pending is not None:
            return
        # An arm shortcut, stick input, or a second trigger cancels this gesture.
        if (sum(buttons) != buttons[LB] or not self.sticks_centered
                or min(map(abs, axes[4:])) > self.pad.settings["deadzone"]):
            self.pad.invalidate()
            return
        self.pad.receive(axes, buttons, stamp, adjustable=False, switchable=False)
        if self.pad.gripper_intent in ("open", "close"):
            self._transaction(int(self.pad.gripper_intent == "close"))

    def snapshot(self):
        """Return an immutable-by-convention snapshot for the read-only web page."""
        online = self.clock() - self.last_pad < self.timeout
        if self.block:
            state = self.block
        elif not online:
            state = "offline"
        elif not self.sticks_centered:
            state = "center"
        elif not self.link:
            state = "holding" if self.actions.hold == REQUEST else "locked"
        elif self.pending is not None:
            state = "pending"
        elif self.pad.enabled and self.pad.grip_ready:
            state = "select"
        else:
            state = "ready" if self.pad.ready and max(self.buttons[1:]) <= self.pad.settings["deadzone"] else "release"
        return dict(state=state, fault=self.fault, control=bool(self.link),
                    pad=self.buttons if online else None, io=self.io,
                    mode=self.frame.mode if self.frame else None, events=list(self.events))
