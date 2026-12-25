"""Check TCP velocity mapping independently of ROS and physical devices."""

import math
from pathlib import Path
import unittest

import yaml

from dobot_nova5_moveit.teleoperation.mapping import (
    A, B, X, Y, LB, RB, MENU, L3, R3, REQUEST, ENABLE, EXIT, CLEAR, GamepadActions, Teleop, ZERO,
)


CONFIG = Path(__file__).resolve().parents[1] / "config/teleoperation/xbox.yaml"
SETTINGS = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))


class MappingTest(unittest.TestCase):
    """Exercise the deadman switch, six directions and recovery paths."""

    def setUp(self):
        """Start with an unarmed controller and a simulated monotonic clock."""
        self.pad = Teleop(SETTINGS)
        self.now = 0.

    def sample(self, keys=(), sticks=(0., 0., 0., 0.), inhibit="", count=1):
        """Send 50 Hz samples and return the final state and emitted twist."""
        buttons = [int(i in keys) for i in range(21)]
        for _ in range(count):
            self.now += .02
            self.pad.receive((*sticks, 0., 0.), buttons, self.now, not inhibit)
            result = self.pad.tick(self.now, inhibit)
        return result

    def arm(self):
        """Pass through neutral before pressing LB."""
        self.assertEqual(self.sample(), ("READY", ZERO))
        self.assertEqual(self.sample([9]), ("ENABLED", ZERO))

    def test_directions(self):
        """Verify both signs for each independent control axis and button."""
        for reference, channels in (("BASE", (1, 0, 2, 4, 3, 5)), ("TOOL", range(6))):
            self.pad.reference = reference
            self.check_directions(channels)

    def check_directions(self, channels):
        """Test up, left, lift, pitch controls and yaw in the selected frame."""
        for control, axis in enumerate((1, 0, 3, None, None, 2)):
            channel = channels[control]
            polarity = -1 if self.pad.reference == "BASE" and control in (1, 4) else 1
            for sign in (-1, 1):
                self.arm()
                keys, sticks = [9], [0.] * 4
                if axis is None:
                    keys.append((11 if control == 3 else 13) + int(sign < 0))
                else:
                    sticks[axis] = sign
                command = self.sample(keys, sticks)[1]
                self.assertGreater(polarity * sign * command[channel], 0.)
                self.assertEqual(sum(map(bool, command)), 1)

    def test_norms_and_ramps_with_rb(self):
        """Bound diagonal speeds and acceleration in translation and rotation."""
        self.arm()
        for rb in (False, True):
            keys = [9, 11, 13] + ([10] if rb else [])
            sticks = (1., 1., 1., 1.)
            self.sample([9])
            first = self.sample(keys, sticks)[1]
            self.assertAlmostEqual(math.hypot(*first[:3]), SETTINGS["linear_accel_m_s2"]*.02)
            self.assertAlmostEqual(math.hypot(*first[3:]), SETTINGS["angular_accel_rad_s2"]*.02)
            final = self.sample(keys, sticks, count=25)[1]
            self.assertAlmostEqual(math.hypot(*final[:3]), SETTINGS["linear_speed_m_s"])
            self.assertAlmostEqual(math.hypot(*final[3:]), SETTINGS["angular_speed_rad_s"])

    def test_speed_selector(self):
        """Scale both velocity norms, independently of RB."""
        for percent in (10, 50, 100):
            self.sample()
            self.pad.set_speed(percent, self.now)
            self.assertEqual(self.pad.speed_percent, percent)
            for rb in (False, True):
                self.arm()
                keys = [LB, 11] + ([RB] if rb else [])
                values = self.sample(keys, (1., 1., 0., 0.), count=25)[1]
                scale = percent/100
                self.assertAlmostEqual(math.hypot(*values[:3]), scale*SETTINGS["linear_speed_m_s"])
                self.assertAlmostEqual(math.hypot(*values[3:]), scale*SETTINGS["angular_speed_rad_s"])
                self.assertEqual(self.sample()[1], ZERO)

    def test_invalid_or_busy_speed_change(self):
        """Reject stale, unbounded, moving and unfocused requests without deferral."""
        self.pad.set_speed(50, self.now)
        self.assertEqual(self.pad.speed_percent, 100)
        self.sample()
        self.pad.set_speed(40, self.now)
        for invalid in (-10, 0, 1, 35, 101, 255):
            self.pad.set_speed(invalid, self.now)
        self.pad.set_speed(100, self.now+.2)
        self.assertEqual(self.pad.speed_percent, 40)
        self.arm()
        self.pad.set_speed(90, self.now)
        self.sample([LB], (0., 1., 0., 0.))
        self.pad.set_speed(80, self.now)
        self.assertEqual(self.pad.speed_percent, 40)
        self.sample([], (0., .5, 0., 0.))
        self.pad.set_speed(70, self.now)
        self.sample(inhibit="FOCUS WINDOW")
        self.pad.set_speed(60, self.now)
        self.sample()
        self.assertEqual(self.pad.speed_percent, 70)

    def test_trigger_steps(self):
        """Require a fresh release and a single distinct pull for each speed change."""
        def triggers(left, right, keys=(), adjustable=True):
            """Send an otherwise centered SDL sample to the controller."""
            self.now += .02
            buttons = [int(i in keys) for i in range(15)]
            self.pad.receive((*ZERO[:4], left, right), buttons, self.now, adjustable=adjustable)
            self.assertEqual(self.pad.tick(self.now)[1], ZERO)

        triggers(-1., 0.)
        self.assertEqual(self.pad.speed_percent, 100)
        triggers(0., 0.)
        for left in (-.3, -.7, -1., -.5, -.9):
            triggers(left, 0.)
        self.assertEqual(self.pad.speed_percent, 100)
        triggers(0., 0.)
        self.assertEqual(self.pad.speed_percent, 90)
        triggers(1., 1.)
        triggers(0., 1.)
        triggers(0., 0.)
        triggers(0., 1., [LB])
        triggers(0., 1.)
        triggers(0., 0., adjustable=False)
        triggers(0., 1.)
        self.assertEqual(self.pad.speed_percent, 90)
        triggers(0., 0.)
        triggers(0., 1.)
        triggers(0., 0.)
        self.assertEqual(self.pad.speed_percent, 100)
        for _ in range(11):
            triggers(0., 0.)
            triggers(1., 0.)
        triggers(0., 0.)
        self.assertEqual(self.pad.speed_percent, 10)

    def test_trigger_roles(self):
        """Let LB consume a held trigger without also changing the arm speed."""
        def pull(keys, left, right):
            """Return the intent of one SDL sample with both sticks centered."""
            self.now += .02
            self.pad.receive((*ZERO[:4], left, right), [int(i in keys) for i in range(15)], self.now)
            self.assertEqual(self.pad.tick(self.now)[1], ZERO)
            return self.pad.gripper_intent

        self.sample()
        self.pad.set_speed(50, self.now)
        for lt, rt, action in ((.8, 0., "open"), (0., .8, "close")):
            self.assertEqual(pull([], lt, rt), "idle")
            self.assertEqual(pull([LB], lt, rt), action)
            self.assertEqual(pull([], lt, rt), "idle")
            self.assertEqual(pull([LB, RB], lt, rt), action)
            self.assertEqual(pull([], lt, rt), "idle")
            self.sample()
            self.assertEqual(self.pad.speed_percent, 50)
        self.assertEqual(pull([LB], .8, .8), "idle")
        self.assertEqual(pull([LB], 0., .8), "close")
        self.assertEqual(pull([LB], .8, 0.), "open")
        self.pad.tick(self.now + .3)
        self.assertEqual(self.pad.gripper_intent, "idle")

    def test_reference_shortcut(self):
        """Switch once per neutral Menu-Y chord and keep the choice across input gaps."""
        self.assertEqual(self.pad.frame_id, "base_link")
        self.sample()
        self.sample([MENU])
        self.assertEqual(self.sample([MENU, Y], count=80), ("RELEASE LB", ZERO))
        self.assertEqual(self.pad.frame_id, "Link6")
        self.assertFalse(self.pad.reset_requested)
        self.sample([MENU], count=80)
        self.assertFalse(self.pad.reset_requested)
        self.assertEqual(self.sample([LB])[1], ZERO)
        self.assertFalse(self.pad.enabled)
        self.pad.invalidate()
        self.sample([MENU, Y])
        self.assertEqual(self.pad.reference, "TOOL")
        self.sample()
        self.sample([MENU, Y])
        self.assertEqual(self.pad.reference, "BASE")

    def test_invalid_reference_shortcuts(self):
        """Require full release after mixed controls, stale input or a moving arm."""
        for keys in ([Y], [MENU, X], [LB, MENU, Y], [MENU, Y, 11]):
            self.sample()
            self.sample(keys)
            self.sample([MENU, Y])
            self.assertEqual(self.pad.reference, "BASE")
        for axes, stationary in ((ZERO, False), (ZERO[:5]+(.9,), True)):
            self.sample()
            self.now += .02
            self.pad.receive(axes, [int(i in (MENU, Y)) for i in range(15)], self.now,
                             switchable=stationary)
            self.sample([MENU, Y])
            self.assertEqual(self.pad.reference, "BASE")

    def test_startup_release_and_interlock(self):
        """Require a fresh LB press after startup and faults, regardless of stick position."""
        stick = (0., 1., 0., 0.)
        self.assertEqual(self.sample([LB], stick), ("RELEASE LB", ZERO))
        for _ in range(2):
            self.assertEqual(self.sample([], stick)[1], ZERO)
            self.assertGreater(self.sample([LB], stick)[1][1], 0.)
        self.assertEqual(self.sample([LB], stick, "NO FEEDBACK")[1], ZERO)
        self.assertEqual(self.sample([LB], stick)[1], ZERO)
        self.sample([], stick)
        self.assertGreater(self.sample([LB], stick)[1][1], 0.)

    def test_direction_before_lb(self):
        """Accept a held D-pad direction and RB on LB press."""
        self.assertEqual(self.sample([RB, 14])[1], ZERO)
        self.assertGreater(self.sample([LB, RB, 14])[1][3], 0.)
        self.assertEqual(self.sample([LB, RB]), ("ENABLED", ZERO))
        self.assertGreater(self.sample([LB, RB, 14])[1][3], 0.)

    def test_switch_with_stick(self):
        """Switch axes while the arm is idle even with deflected sticks."""
        self.sample([], (.8, 0., 0., 0.))
        self.sample([MENU, Y], (.8, 0., 0., 0.))
        self.assertEqual(self.pad.reference, "TOOL")

    def test_timeout(self):
        """Reject stale commands and reconnects with LB still down."""
        self.arm()
        self.sample([9, 11])
        self.now += SETTINGS["input_timeout_s"] + .01
        self.assertEqual(self.pad.tick(self.now), ("NO GAMEPAD", ZERO))
        self.assertEqual(self.sample([9, 11])[1], ZERO)
        self.arm()
        self.now += 1.
        self.assertEqual(self.sample([9, 11])[1], ZERO)

    def test_malformed_sample(self):
        """Disarm on invalid samples even if they arrive between ticks."""
        for axes, buttons in (([0.]*5, [0]*21), ([0.]*6, [0]*12), ([0.]*6, [2]*21),
                              ([math.nan]*6, [0]*21), ([1.2]*6, [0]*21)):
            self.arm()
            self.pad.receive(axes, buttons, self.now)
            self.assertEqual(self.sample([9, 11])[1], ZERO)

    def test_view_does_not_toggle_pause(self):
        """Leave manual motion available after releasing View."""
        self.arm()
        self.assertEqual(self.sample([4], count=12), ("RELEASE LB", ZERO))
        self.assertEqual(self.sample(), ("READY", ZERO))
        self.assertEqual(self.sample([LB, 13])[0], "ENABLED")

    def test_menu(self):
        """Require a deliberate neutral hold and release before another reset."""
        self.sample([6], count=80)
        self.assertFalse(self.pad.reset_requested)
        self.arm()
        self.sample([6, 9], count=80)
        self.sample([6], count=20)
        self.assertFalse(self.pad.reset_requested)
        self.sample()
        self.sample([6], count=70)
        self.assertTrue(self.pad.reset_requested)
        self.pad.invalidate()
        self.sample([6], count=70)
        self.assertFalse(self.pad.reset_requested)

    def test_reserved_controls(self):
        """Ignore stick clicks, mixed triggers and stick jitter during a hold."""
        self.arm()
        buttons = [int(i in [7, 9]) for i in range(21)]
        self.pad.receive([.05, -.04, .03, -.02, 1., 1.], buttons, self.now)
        self.assertEqual(self.pad.tick(self.now), ("ENABLED", ZERO))

    def test_shortcuts_stop_motion(self):
        """Release the motion deadman on any conflicting shortcut, even with LB held."""
        for key in (A, B, X, Y, R3, MENU):
            self.arm()
            self.sample([LB, 11])
            self.assertEqual(self.sample([LB, 11, key])[1], ZERO)
            self.assertEqual(self.sample([LB, 11])[1], ZERO)

    def test_chord_is_not_reset(self):
        """Suppress simulator reset while entering or releasing a Menu chord."""
        for key in (A, B, X):
            self.sample()
            self.sample([MENU], count=10)
            self.sample([MENU, key], count=110)
            self.sample([MENU], count=80)
            self.assertFalse(self.pad.reset_requested)

    def test_invalid_parameters(self):
        """Reject unsafe arithmetic before a command can be generated."""
        for name, value in (("deadzone", 1.),
                            ("linear_speed_m_s", -1.), ("input_timeout_s", math.inf)):
            with self.assertRaises(ValueError):
                Teleop({**SETTINGS, name: value})


class GamepadActionsTest(unittest.TestCase):
    """Test operator intent, focus changes and shortcut durations without robot I/O."""

    def setUp(self):
        """Begin each test with no prior gamepad samples."""
        self.keys = GamepadActions()
        self.now = 0.

    def send(self, *keys, count=1, axes=ZERO, focused=True):
        """Replay exact 50 Hz input samples and collect all discrete actions."""
        buttons = [int(i in keys) for i in range(21)]
        events = []
        for _ in range(count):
            self.now += .02
            event = self.keys.receive(axes, buttons, self.now, focused)
            if event:
                events.append(event)
        return events

    def test_operator_request(self):
        """Require 0.5 seconds of actual chord samples and release after consumption."""
        for face, action in ((A, ENABLE), (X, REQUEST)):
            self.send()
            self.send(MENU, count=30)
            self.send(MENU, face, count=25)
            self.assertEqual(self.keys.hold, action)
            self.assertFalse(self.keys.done)
            self.send(MENU, face, count=2)
            self.assertTrue(self.keys.done)
            self.keys.reset()
            self.send(MENU, face, count=100)
            self.assertIsNone(self.keys.hold)

    def test_frame_chord_cannot_enable(self):
        """Keep Menu-Y separate from dashboard, trail and enable shortcuts."""
        self.send()
        self.assertEqual(self.send(MENU, Y, count=80), [])
        self.assertIsNone(self.keys.hold)
        self.assertFalse(self.keys.done)
        self.send(MENU, A, count=100)
        self.assertIsNone(self.keys.hold)
        self.send()
        self.send(MENU, A, count=80)
        self.assertEqual(self.keys.hold, ENABLE)
        self.assertTrue(self.keys.done)

    def test_shortcuts_with_stick_deflection(self):
        """Allow both sticks to move throughout an exclusive Menu chord."""
        for button, action in ((L3, CLEAR), (X, REQUEST), (A, ENABLE)):
            self.send(axes=(.9, -.7, .2, .5, 0., 0.))
            self.send(MENU, button, axes=(-.6, .2, .5, -.4, 0., 0.), count=30)
            self.assertEqual(self.keys.hold, action)
            self.assertTrue(self.keys.done)

    def test_alarm_chord(self):
        """Require 0.5 seconds of neutral Menu and L3 without any competing action."""
        self.send(MENU, L3, count=110)
        self.assertIsNone(self.keys.hold)
        self.send()
        self.send(MENU)
        self.assertEqual(self.send(MENU, L3, count=25), [])
        self.assertEqual(self.keys.hold, CLEAR)
        self.assertFalse(self.keys.done)
        self.send(MENU, L3, count=2)
        self.assertTrue(self.keys.done)
        self.send(MENU, L3, LB)
        self.send(MENU, L3, count=110)
        self.assertIsNone(self.keys.hold)

    def test_bad_chords(self):
        """Reject held-at-start, single-button, mixed and switched requests."""
        self.send(MENU, A, count=100)
        self.assertIsNone(self.keys.hold)
        for extra in (LB, RB, B, X, Y, R3, 11):
            self.send()
            self.send(MENU, A, count=20)
            self.assertFalse(self.keys.done)
            self.send(MENU, A, extra)
            self.send(MENU, A, count=100)
            self.assertIsNone(self.keys.hold)
        for keys in ((A,), (X,), (MENU, X)):
            self.send()
            self.send(*keys, count=12)
            self.send(MENU, A, count=100)
            self.assertIsNone(self.keys.hold)

    def test_hold_interruptions(self):
        """Require neutral after stale input, drift, release, lost focus or malformed data."""
        for condition in ("gap", "unfocused", "release", "drift", "bad"):
            self.send()
            self.send(MENU, X, count=20)
            self.assertFalse(self.keys.done)
            if condition == "gap":
                self.now += .2
            elif condition == "unfocused":
                self.send(MENU, X, focused=False)
            elif condition == "release":
                self.send(MENU)
            else:
                self.send(MENU, X, axes=ZERO[:5] if condition == "bad" else (0.,)*5+(.3,))
            self.send(MENU, X, count=100)
            self.assertIsNone(self.keys.hold)

    def test_display_only(self):
        """Generate one event per press with no exit on a brief hold."""
        for key, action in ((Y, "trail"), (R3, "home")):
            self.send()
            self.assertEqual(self.send(key, count=120), [action])
            self.send()
            self.assertEqual(self.send(LB, key), [])
        for prefix in (B, MENU):
            self.send()
            self.send(prefix)
            self.assertEqual(self.send(MENU, B, count=95), [])
            self.assertEqual(self.send(MENU, B, count=150), [EXIT])
