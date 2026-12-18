"""Map SDL inputs to TCP velocities in the selected base or flange axes."""

import math


ZERO = (0.0,) * 6
FRAME_IDS = {"BASE": "base_link", "TOOL": "Link6"}
SPEED_STEP = 10
SPEED_LEVELS = tuple(range(SPEED_STEP, 101, SPEED_STEP))
# Standard SDL game controller indices after applying the per-device mapping.
A, B, X, Y, VIEW, GUIDE, MENU, L3, R3, LB, RB = range(11)
REQUEST = "MENU+X"
ENABLE = "MENU+A"
EXIT = "MENU+B"
CLEAR = "MENU+L3"
HOLDS = {REQUEST: 1.5, ENABLE: 1.5, EXIT: 2.0, CLEAR: 2.0}
CHORDS = {frozenset((MENU, X)): REQUEST, frozenset((MENU, A)): ENABLE,
          frozenset((MENU, B)): EXIT, frozenset((MENU, L3)): CLEAR}


def valid_sample(axes, buttons):
    """Validate the complete SDL sample before interpreting any button."""
    return (len(axes) == 6 and len(buttons) >= 15
            and all(b in (0, 1) for b in buttons)
            and all(math.isfinite(x) and abs(x) <= 1.001 for x in axes))


class GamepadActions:
    """Recognize deliberate, neutral shortcuts independently of the motion deadman."""

    def __init__(self, deadzone=0.10, timeout=0.10):
        """Require a released sample after startup, focus changes and input gaps."""
        self.deadzone = deadzone
        self.timeout = timeout
        self.reset()

    def reset(self):
        """Cancel a pending shortcut and require a new all-released neutral sample."""
        self.last = self.since = self.hold = None
        self.exit_only = False
        self.ready = False
        self.done = False

    def receive(self, axes, buttons, stamp, available=True):
        """Process one fresh sample and return a single view or exit event if due.

        Args:
            axes: SDL stick and trigger positions, all neutral for a shortcut.
            buttons: SDL game controller button states.
            stamp: Source time in monotonic seconds, corrected for transport age.
            available: Whether the input is fresh and the window is focused.

        Returns:
            A one-shot view or exit action. The control node separately checks
            the active hold and its duration before any dashboard transaction.
        """
        if (not available or not valid_sample(axes, buttons)
                or any(abs(value) > self.deadzone for value in axes)):
            self.reset()
            return None
        if self.last is not None and not 0 < stamp-self.last <= self.timeout:
            self.reset()
        self.last = stamp
        pressed = frozenset(i for i, down in enumerate(buttons) if down)
        if not pressed:
            self.reset()
            self.last, self.ready = stamp, True
            return None
        if not self.ready:
            return None
        chord = CHORDS.get(pressed)
        if self.hold is None:
            if pressed == {B}:
                self.exit_only = True
                return None
            if self.exit_only and chord != EXIT:
                self.reset()
                return None
            if pressed == {MENU}:
                return None
            if pressed in ({Y}, {R3}):
                self.reset()
                return "trail" if Y in pressed else "home"
            self.hold = chord
            self.since = stamp
        if chord is None or chord != self.hold:
            self.reset()
            return None
        self.done = stamp-self.since >= HOLDS[self.hold]
        if self.hold == EXIT and self.done:
            self.reset()
            return EXIT
        return None


def shape(value, deadzone):
    """Rescale a centered axis continuously with fine control near the deadzone."""
    magnitude = max(0.0, (abs(value) - deadzone) / (1.0 - deadzone))
    return math.copysign(magnitude * magnitude, value)


def approach(previous, direction, speed, step):
    """Limit one three-vector by its norm and slew rate in SI units."""
    scale = speed / max(1.0, math.hypot(*direction))
    target = tuple(x * scale for x in direction)
    delta = tuple(b - a for a, b in zip(previous, target))
    fraction = step / max(step, math.hypot(*delta))
    return tuple(a + d * fraction for a, d in zip(previous, delta))


class Teleop:
    """Keep enable edges and input freshness independent of the ROS simulation clock."""

    def __init__(self, settings):
        """Validate the operating limits and start with all movement inhibited."""
        self.settings = settings
        for name in ("linear_speed_m_s", "angular_speed_rad_s", "linear_accel_m_s2",
                     "angular_accel_rad_s2", "input_timeout_s", "reset_hold_s", "precision_scale"):
            if not math.isfinite(settings[name]) or settings[name] <= 0:
                raise ValueError(f"{name} must be finite and positive.")
        if not 0 <= settings["deadzone"] < 1 or settings["precision_scale"] > 1:
            raise ValueError("Invalid deadzone or precision scale.")
        self.paused = False
        self.reference = "BASE"
        self.speed_percent = SPEED_LEVELS[-1]
        self.last_tick = None
        self.invalidate()

    def invalidate(self):
        """Drop cached inputs and require neutral sticks and a released LB before arming."""
        self.received = None
        self.center_after = None
        self.ready = self.enabled = False
        self.previous_view = None
        self.menu_ready = self.reset_requested = False
        self.menu_since = None
        self.command = self.direction = ZERO
        self.precision = False
        self.speed_ready = False
        self.frame_ready = self.grip_ready = False
        self.gripper_intent = "idle"

    @property
    def frame_id(self):
        """Return the ROS frame defining the axes of the TCP velocity."""
        return FRAME_IDS[self.reference]

    @property
    def speed_scale(self):
        """Return the selected fraction of the mode limits, including RB precision."""
        return self.speed_percent / 100 * (self.settings["precision_scale"] if self.precision else 1.)

    def can_adjust_speed(self, now):
        """Allow a change only after a fresh, neutral sample with LB released."""
        return (self.speed_ready and self.ready and not self.enabled and not self.paused
                and self.received is not None and 0 <= now-self.received < self.settings["input_timeout_s"])

    def set_speed(self, percent, now):
        """Apply one legal level while idle, without arming or queuing movement."""
        if percent in SPEED_LEVELS and self.can_adjust_speed(now):
            self.speed_percent = percent

    def _triggers(self, axes, buttons, now, adjustable):
        """Consume one LT or RT pull per full release, ignoring mixed inputs."""
        neutral = not any(buttons) and max(map(abs, axes[:4])) <= self.settings["deadzone"]
        left, right = map(abs, axes[4:])
        if not adjustable or not neutral:
            self.speed_ready = False
        elif max(left, right) <= self.settings["deadzone"]:
            self.speed_ready = True
        elif min(left, right) > self.settings["deadzone"]:
            self.speed_ready = False
        elif max(left, right) >= 0.6:
            self.set_speed(self.speed_percent + (SPEED_STEP if right > left else -SPEED_STEP), now)
            self.speed_ready = False

    def _gripper(self, axes):
        """Preview held LB-trigger intent without sending any gripper command."""
        self.gripper_intent = "idle"
        left, right = map(abs, axes[4:])
        if not self.enabled or min(left, right) > self.settings["deadzone"]:
            self.grip_ready = False
        elif max(left, right) <= self.settings["deadzone"]:
            self.grip_ready = True
        elif self.grip_ready and max(left, right) >= 0.6:
            self.gripper_intent = "open" if left > right else "close"

    def _frame_shortcut(self, axes, buttons, switchable):
        """Consume Menu then Y once, including rejected chords, until full release."""
        if (self.paused or not switchable or max(map(abs, axes)) > self.settings["deadzone"]):
            self.frame_ready = False
        elif not any(buttons):
            self.frame_ready = True
        elif self.frame_ready and buttons[MENU] and buttons[Y] and sum(buttons) == 2:
            self.reference = "TOOL" if self.reference == "BASE" else "BASE"
            self.frame_ready = False
        elif not buttons[MENU] or sum(buttons) != 1:
            self.frame_ready = False

    def receive(self, axes, buttons, now, available=True, *, adjustable=True, switchable=True):
        """Consume one SDL sample and invalidate stale or unavailable controls.

        Args:
            axes: Four stick axes followed by the LT and RT values.
            buttons: SDL button states in controller order.
            now: Monotonic sample time in seconds.
            available: Whether the input interlocks allow this sample.
            adjustable: Whether the controller is idle and accepts trigger steps.
            switchable: Whether fresh feedback confirms the arm is stationary.
        """
        if not available or not valid_sample(axes, buttons):
            self.invalidate()
            return
        if self.received is None or now - self.received >= self.settings["input_timeout_s"]:
            self.invalidate()
        self._triggers(axes, buttons, now, adjustable)
        self._frame_shortcut(axes, buttons, switchable)
        self.received = now
        lb, self.precision = bool(buttons[LB]), bool(buttons[RB])
        view, menu = bool(buttons[VIEW]), bool(buttons[MENU])
        if view and self.previous_view is False:
            self.paused = not self.paused
        self.previous_view = view
        # game_controller_node already inverts SDL axes. Up and left are positive.
        sticks = tuple(shape(x, self.settings["deadzone"]) for x in axes[:4])
        self.direction = (sticks[1], sticks[0], sticks[3],
                          buttons[11] - buttons[12], buttons[13] - buttons[14], sticks[2])
        neutral = not any(self.direction)
        if not menu:
            self.menu_ready = True
        elif sum(buttons) != 1:
            self.menu_ready = False
        if self.menu_ready and menu and neutral:
            if self.menu_since is None:
                self.menu_since = now
            if now - self.menu_since >= self.settings["reset_hold_s"]:
                self.reset_requested = True
                self.menu_ready = False
        else:
            self.menu_since = None
        if view or menu or self.paused or any(buttons[i] for i in (A, B, X, Y, R3)):
            self.ready = self.enabled = False
        elif not lb:
            self.enabled = False
            self.ready = neutral
        elif not self.enabled:
            self.enabled = self.ready and neutral
            self.ready = False
        self._gripper(axes)
        if not self.enabled or neutral:
            self.command = ZERO
            # A held LB may survive a normal stop, but a direction entered
            # during braking must never become a delayed motion request.
            if not self.enabled or (self.center_after is not None and now >= self.center_after):
                self.center_after = None

    def tick(self, now, inhibit=""):
        """Return state and a bounded twist, bypassing ramps on stop or lost feedback."""
        dt = now - self.last_tick if self.last_tick is not None else 0.02
        self.last_tick = now
        timeout = self.settings["input_timeout_s"]
        if dt > timeout or self.received is None or now - self.received > timeout:
            self.invalidate()
            return inhibit or "NO GAMEPAD", ZERO
        if self.menu_since is not None:
            return "HOLD TO RESET", ZERO
        if inhibit:
            self.ready = self.enabled = False
            self.frame_ready = self.grip_ready = False
            self.gripper_intent = "idle"
            self.center_after = None
            self.command = ZERO
            return inhibit, ZERO
        if self.paused:
            return "PAUSED", ZERO
        if not self.enabled:
            return ("READY" if self.ready else "RELEASE LB"), ZERO
        if self.center_after is not None:
            return ("STOPPING" if now < self.center_after else "CENTER STICKS"), ZERO
        if not any(self.direction):
            self.command = ZERO
        else:
            scale = self.speed_scale
            seconds = max(0.0001, min(dt, 0.04))
            self.command = approach(
                self.command[:3], self.direction[:3], scale * self.settings["linear_speed_m_s"],
                seconds * self.settings["linear_accel_m_s2"],
            ) + approach(
                self.command[3:], self.direction[3:], scale * self.settings["angular_speed_rad_s"],
                seconds * self.settings["angular_accel_rad_s2"],
            )
        return ("PRECISION" if self.precision else "ENABLED"), self.command
