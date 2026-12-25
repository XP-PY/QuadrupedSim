"""Operate a standalone CTAG2F120D with Xbox gestures and absolute endpoint targets."""

from collections import deque
from dataclasses import asdict
import math
import time

from .gripper_rtu import GripperChannel, IncompleteFeedback, SPEED, TORQUE
from .mapping import B, CLEAR, EXIT, LB, REQUEST, GamepadActions, Teleop, valid_sample


class GripperSession:
    """Combine fresh feedback and held Xbox gestures without queuing motion."""

    def __init__(self, settings, port, direction, *, speed=SPEED, mode='hold',
                 channel=GripperChannel, clock=time.monotonic):
        """Start read-only until the open endpoint and a deliberate local hold are known."""
        if direction not in ("observe", "min", "max"):
            raise ValueError("Invalid open endpoint.")
        if speed not in (SPEED, 50):
            raise ValueError("Choose 10% for commissioning or 50% for the vendor example.")
        if mode not in ("hold", "once"):
            raise ValueError("Choose hold or once for gripper motion.")
        self.mode = mode
        self.speed = speed
        self.port, self.direction = port, direction
        self.channel, self.clock = channel, clock
        self.pad = Teleop(settings)
        self.timeout = settings["input_timeout_s"]
        self.deadzone = settings["deadzone"]
        shortcuts = {REQUEST: 0.5, CLEAR: 0.5}
        self.actions = GamepadActions(self.deadzone, self.timeout, hold_seconds=shortcuts)
        self.clear_keys = GamepadActions(self.deadzone, self.timeout, hold_seconds=shortcuts)
        self.clear_deadline = None
        self.exit_keys = GamepadActions(self.deadzone, self.timeout)
        self.events = deque(maxlen=8)
        self.link = self.frame = self.limits = None
        self.last_pad = self.last_read = self.next_read = -math.inf
        self.buttons = (False, 0., 0.)
        self.control = self.stopping = False
        self.target = self.intent = None
        self.replay_target = None
        self.completed = None
        self.torque_stop = False
        self.active = False
        self.yield_to_pad = False
        self.checked_at = -math.inf
        self.block, self.fault = "port", ""

    def event(self, kind, value=""):
        """Keep only recent state changes and actual transactions."""
        self.events.appendleft((time.strftime("%H:%M:%S"), kind, value))

    def _cancel(self, *, rearm=False):
        """Stop the active move and optionally keep tracking both controls in hold mode."""
        self.target = self.intent = None
        if self.active:
            self.active = False
            try:
                self.link.stop()
                self.event("stop")
            except (OSError, ValueError) as error:
                self.control = False
                self.actions.reset()
                self.fault = "unknown"
                self.event("error", str(error)[:140])

        if rearm and self.mode == "hold" and self.control:
            self.checked_at = self.next_read = self.clock()
        else:
            self.pad.invalidate()
            self.replay_target = None
            self.completed = None
            self.torque_stop = False

    def revoke(self):
        """Drop authorization, including any partial Menu+X hold."""
        self._cancel()
        self.actions.reset()
        if self.control:
            self.event("disconnect", self.fault)
        self.control = False

    def close(self):
        """Revoke movement before releasing the USB descriptor."""
        self.revoke()
        if self.link:
            self.link.close()
            self.link = None

    def _failed(self, error):
        """Discard old observations and never replay a transaction after a fault."""
        self.clear_keys.reset()
        if self.clear_deadline is not None:
            self.clear_deadline = None
            self.fault = "reset_unknown"
        state = "feedback" if self.link else "port"
        if isinstance(error, IncompleteFeedback):
            state = "partial"
        if self.target is not None:
            self.fault = "unknown" if self.active else "prepare"
        if self.block != state or not self.events:
            self.event("error", str(error)[:140])
        self.close()
        self.block = state
        self.frame = self.limits = None
        self.next_read = self.clock() + .8

    def observe(self):
        """Poll even with the Xbox asleep and stop motion on lost or unsafe input."""
        now = self.clock()
        # The arm loop owns RB and input freshness during linked replay. Serial
        # transactions can span multiple input samples while that loop stays live.
        replay = self.replay_target is not None
        if not replay and (now - self.last_pad >= self.timeout or now - self.last_read >= self.timeout):
            self.clear_keys.reset()
            if self.control:
                self.fault = "pad_gap" if now - self.last_pad >= self.timeout else "feedback_gap"
            self.revoke()
        # Yield one spin after serial transactions so a feedback poll cannot starve the Xbox callback.
        if self.yield_to_pad:
            self.yield_to_pad = False
            return
        if self.stopping or now < self.next_read:
            return
        try:
            if self.link is None:
                self.link = self.channel(self.port)
            frame = self.link.feedback()
            block = frame.inhibit()
            if not block and self.limits is None:
                try:
                    self.limits = self.link.limits()
                except OSError as error:
                    raise IncompleteFeedback(f"Cannot read position profile: {error}") from error
                except ValueError as error:
                    if self.block != "profile":
                        self.event("error", str(error)[:140])
                    block = "profile"
            if not block and not self.limits[0] <= frame.position <= self.limits[1]:
                block = "range"
            if self.frame is None:
                self.event("online", frame.position)
            if frame.drop_warning and not (self.frame and self.frame.drop_warning):
                self.event("drop_warning", frame.position)
            if block == "alarm" and (self.frame is None or
                    (frame.alarm_a, frame.alarm_b) != (self.frame.alarm_a, self.frame.alarm_b)):
                self.clear_keys.reset()
                self.event("alarm", (frame.alarm_a, frame.alarm_b, frame.position))
            if block != "alarm" or frame.speed or frame.homing:
                self.clear_keys.reset()
            if self.clear_deadline is not None:
                if block != "alarm":
                    self.clear_deadline = None
                    self.fault = ""
                    self.event("cleared")
                elif self.clock() >= self.clear_deadline:
                    self.clear_deadline = None
                    self.fault = "reset_failed"
                    self.event("reset_failed")
            self.frame, self.block = frame, block
            self.last_read = self.clock()
            self.next_read = self.last_read + (.04 if self.control else .06)
            if block or (not replay and self.last_read - self.last_pad >= self.timeout):
                if self.control and not block:
                    self.fault = "pad_gap"
                self.revoke()
                if block:
                    self.limits = None
            elif self.active:
                self._check_motion()
        except (OSError, ValueError) as error:
            self._failed(error)

    def _check_motion(self):
        """Apply the torque status bit only to closing and monitor progress in both directions."""
        distance = abs(self.frame.position - self.target)
        # Register 0x0401 bit 0 may still refer to the preceding command on the first poll.
        if distance < self.best_distance or self.frame.speed or not (self.frame.status & 1):
            self.awaiting_start = False
        if distance < self.best_distance:
            self.best_distance = distance
            self.last_progress = self.clock()
        contact = self.intent == "close" and self.frame.status & 8
        replay = self.replay_target is not None
        arrived = distance == 0 or (replay and not self.awaiting_start and self.frame.status & 1)
        if arrived and self.frame.speed == 0 and not (contact and replay):
            self.completed = self.intent
            self.event("reached", self.frame.position)
            self.active = False
            self._cancel(rearm=True)
        elif contact:
            self.event("torque", (self.frame.position, self.target))
            self._cancel(rearm=True)
            if self.mode == "hold" and self.control:
                self.completed = "close"
                self.torque_stop = True
        elif not replay and self.clock() - self.last_progress > 2.:
            self.fault = "timeout"
            self.event(self.fault, (self.frame.position, self.target))
            self.revoke()

    def _select_endpoint(self, intent):
        """Choose the verified open or closed endpoint without writing any register."""
        low, high = self.limits
        target = high if (intent == "open") == (self.direction == "max") else low
        if self.frame.position == target:
            self.completed = intent
            self.event("limit", target)
            self._cancel(rearm=True)
            return
        self.target, self.intent = target, intent
        self.selected_at = self.clock()

    def _gesture(self, axes, buttons, stamp):
        """Accept one endpoint request and ignore subsequent gestures during a one-shot move."""
        # B, exit, input freshness and feedback interlocks are handled outside this method.
        if self.mode == "once" and self.active:
            return
        if sum(buttons) != buttons[LB]:
            self._cancel()
            return
        was_enabled = self.pad.enabled
        self.pad.receive(axes, buttons, stamp, adjustable=False, switchable=False)
        if self.pad.enabled and not was_enabled:
            # Keep profile reads and the SDK call in different input cycles.
            if self.link.limits() != self.limits:
                self.fault = "prepare"
                raise ValueError("Position limits changed.")
            self.checked_at = self.clock()
            self.next_read = self.checked_at
            self.yield_to_pad = True
        intent = self.pad.gripper_intent
        if intent == self.completed:
            return
        self.completed = None
        self.torque_stop = False
        if self.target is None:
            if (intent not in ("open", "close") or self.frame.speed != 0
                    or self.last_read < self.checked_at):
                return
            self._select_endpoint(intent)
            if self.target is None or self.mode == "hold":
                return
        if intent != self.intent or (not self.active and self.frame.speed != 0):
            self._cancel(rearm=intent != self.intent)
            return
        if self.active or (self.mode == "hold" and stamp <= self.selected_at):
            return
        self._trigger(intent)

    def follow(self, stamp, target):
        """Update the absolute destination while the previous replay move is in progress."""
        if (not self.control or self.block or self.stopping or self.mode != "hold"
                or stamp <= self.last_pad or not self.limits[0] <= target <= self.limits[1]):
            self.revoke()
            return
        self.last_pad = stamp
        if self.replay_target == target:
            return
        closing = (target > self.frame.position) == (self.direction == "min")
        if self.torque_stop and (closing or target == self.frame.position):
            return
        self.replay_target = target
        self.completed, self.torque_stop = None, False
        if target == self.frame.position and not self.active and not self.frame.speed:
            self.completed = "close" if closing else "open"
            return
        self.target = target
        self.intent = "close" if closing else "open"
        try:
            self._trigger(self.intent)
        except (OSError, ValueError) as error:
            self._failed(error)

    def _trigger(self, intent):
        """Issue the selected absolute move and start tracking measured progress."""
        self.active = True
        self.last_progress = self.clock()
        self.awaiting_start = True
        self.best_distance = abs(self.frame.position - self.target)
        self.event(intent, self.target)
        self.link.move(self.target, self.speed)
        # Back-to-back replay writes must still poll the torque bit.
        self.yield_to_pad = self.replay_target is None
        self.event("ack", self.target)
        self.next_read = self.clock()

    def _reset_gesture(self, axes, buttons, stamp):
        """Consume one button hold for the same stationary alarm and verify by polling."""
        self.clear_keys.receive(axes, buttons, stamp)
        if self.clear_keys.hold != CLEAR or not self.clear_keys.done:
            return
        self.clear_keys.reset()
        self.revoke()
        try:
            self.link.verify_model()
            fresh = self.link.feedback()
            if (self.stopping or self.clock() - stamp >= self.timeout or fresh.homing or fresh.speed
                    or (fresh.alarm_a, fresh.alarm_b) != (self.frame.alarm_a, self.frame.alarm_b)):
                self.event("reset_cancelled")
                self.next_read = self.clock()
                return
            self.clear_deadline = self.clock() + 1.
            self.link.clear_alarm()
            self.event("reset_sent")
            self.next_read = self.clock()
        except (OSError, ValueError) as error:
            self._failed(error)

    def receive(self, axes, buttons, stamp, single_source=True, *, linked=False):
        """Consume fresh input, gating linked writes on a released arm-controller sample."""
        now = self.clock()
        if (not single_source or not valid_sample(axes, buttons)
                or not 0 <= now - stamp < self.timeout or stamp <= self.last_pad):
            self.revoke()
            self.clear_keys.reset()
            self.exit_keys.reset()
            self.last_pad = -math.inf
            return
        if stamp - self.last_pad >= self.timeout:
            self.revoke()
        self.last_pad = stamp
        self.buttons = (bool(buttons[LB]), abs(axes[4]), abs(axes[5]))
        if self.exit_keys.receive(axes, buttons, stamp) == EXIT:
            self.stopping = True
        if (not linked and self.block == "alarm" and self.direction != "observe" and not self.stopping
                and self.clear_deadline is None and now - self.last_read < self.timeout
                and not self.frame.homing and not self.frame.speed):
            self._reset_gesture(axes, buttons, stamp)
            return
        self.clear_keys.reset()
        if (self.block or self.direction == "observe" or self.stopping or buttons[B]
                or now - self.last_read >= self.timeout):
            self.revoke()
            return
        if linked and not self.control:
            if (any(buttons) or self.frame.speed
                    or self.fault not in ("", "pad_gap", "feedback_gap")):
                return
            self.fault = ""
            self.control = True
            self.event("control")
        if not self.control:
            self.actions.receive(axes, buttons, stamp)
            if self.actions.hold == REQUEST and self.actions.done and self.frame.speed == 0:
                self.control = True
                self.fault = ""
                self.event("control")
                self.actions.reset()
            return
        try:
            self._gesture(axes, buttons, stamp)
        except (OSError, ValueError) as error:
            self._failed(error)

    def snapshot(self):
        """Return a read-only view of the link, measured data and operator actions."""
        online = self.replay_target is not None or self.clock() - self.last_pad < self.timeout
        if self.clear_deadline is not None:
            state = "reset_pending"
        elif self.clear_keys.hold == CLEAR:
            state = "reset_hold"
        elif self.block:
            state = self.block
        elif self.direction == "observe":
            state = "observe"
        elif not online:
            state = "offline"
        elif self.active and self.mode == "once":
            state = "moving"
        elif not self.control:
            state = "holding" if self.actions.hold == REQUEST else "locked"
        elif self.target is not None:
            state = "moving" if self.active else "confirm"
        elif self.completed:
            state = "torque_stop" if self.torque_stop else "reached"
        elif self.pad.enabled:
            state = "select"
        else:
            state = "ready" if self.pad.ready else "release"
        return dict(state=state, mode=self.mode, fault=self.fault, control=self.control, port=self.port,
                    pad=self.buttons if online else None, target=self.target, limits=self.limits,
                    reached_target=self.replay_target if state == "reached" else None,
                    drop_warning=bool(self.frame and self.frame.drop_warning),
                    feedback=asdict(self.frame) if self.frame else None, direction=self.direction,
                    speed=self.speed, torque=TORQUE, events=list(self.events))
