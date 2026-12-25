"""Test USB gripper transactions and operator gestures without real hardware."""

from dataclasses import replace
import os
from pathlib import Path
import unittest
from unittest.mock import Mock, call, patch

import yaml

from dobot_nova5_moveit.teleoperation.gripper import GripperSession
from dobot_nova5_moveit.teleoperation.gripper_rtu import Feedback, GripperChannel, IncompleteFeedback, changingtek_sdk
from dobot_nova5_moveit.teleoperation.linked_gripper import LinkedGripper
from dobot_nova5_moveit.teleoperation.mapping import A, B, L3, LB, MENU, X


SETTINGS = yaml.safe_load((Path(__file__).resolve().parents[1] / "config/teleoperation/xbox.yaml").read_text())
MODEL = [0x4354, 0x4147, 0x3246, 0x3132, 0x3044] + [0] * 11
IDLE = Feedback(0x8015, 0, 0, 0, 500, 0, 0)


class ProtocolTest(unittest.TestCase):
    """Validate register use and readback independently of the SDL interface."""

    def setUp(self):
        """Replace only the Modbus instrument, leaving the actual register logic intact."""
        self.link = GripperChannel.__new__(GripperChannel)
        self.link.device = self.device = Mock()
        self.link.motor = Mock()

    def test_feedback(self):
        """Combine signed words without confusing speed or current with position."""
        self.device.read_registers.side_effect = [[0x8015], [0, 0], [0], [65535, 65534, 15, 8]]
        self.assertEqual(self.link.feedback(), replace(IDLE, position=-2, speed=15, current=8))
        self.assertEqual(self.device.method_calls, [
            call.read_registers(0x401, 1, functioncode=3),
            call.read_registers(0x402, 2, functioncode=3),
            call.read_registers(0x411, 1, functioncode=3),
            call.read_registers(0x418, 4, functioncode=3)])

    def test_partial_response(self):
        """Distinguish a valid status followed by a read error from a silent device."""
        self.device.read_registers.side_effect = [[0x8015], OSError("No alarm registers.")]
        with self.assertRaises(IncompleteFeedback):
            self.link.feedback()
        self.device.read_registers.side_effect = OSError("No response.")
        with self.assertRaises(OSError) as caught:
            self.link.feedback()
        self.assertNotIsInstance(caught.exception, IncompleteFeedback)

    def test_profile(self):
        """Reject incremental, disabled, unmapped and inverted profiles."""
        for profile in ([[0, 0], [0], [1], [0, 0, 0, 1000]],
                        [[1, 1], [0], [1], [0, 0, 0, 1000]],
                        [[1, 0], [1], [1], [0, 0, 0, 1000]],
                        [[1, 0], [0], [0], [0, 0, 0, 1000]],
                        [[1, 0], [0], [1], [0, 1, 0, 0]]):
            self.device.read_registers.side_effect = [MODEL, *profile]
            with self.assertRaises(ValueError):
                self.link.limits()
        self.device.read_registers.side_effect = [MODEL, [1, 0], [0], [1], [65535, 65535, 0, 999]]
        self.assertEqual(self.link.limits(), (-1, 999))

    def test_wrong_model(self):
        """Block writes when a different device occupies a reused USB path."""
        self.device.read_registers.return_value = [0] * 16
        with self.assertRaisesRegex(ValueError, "CTAG2F120D"):
            self.link.limits()
        self.device.write_registers.assert_not_called()

    def test_write_scope(self):
        """Use the vendor trigger in one call and stop independently."""
        self.link.move(-2, 10)
        with patch("dobot_nova5_moveit.teleoperation.gripper_rtu.changingtek_sdk") as sdk:
            sdk.return_value.REG_MOTION_TRIGGER = 0x108
            self.link.stop()
        self.link.motor.temp_move.assert_called_once_with(
            position_mm=-2, speed_pct=10, force_pct=25, accel=60, decel=60, trigger=True)
        self.assertEqual(self.device.method_calls, [call.write_register(0x108, 3, functioncode=6)])

    def test_vendor_writes(self):
        """Run the vendor implementation against a mock instrument when available."""
        if not os.getenv("CHANGINGTEK_SDK") and not Path(
                "assert/伺服步进使用资料-外发/sdk/changingtek_p_rtu_Servo.py").is_file():
            self.skipTest("ChangingTek SDK unavailable.")
        try:
            sdk = changingtek_sdk()
        except ModuleNotFoundError as error:
            self.skipTest(str(error))
        with patch.object(sdk.minimalmodbus, "Instrument", return_value=self.device):
            self.link.motor = sdk.MotorController("unused")
        self.device.reset_mock()
        self.link.move(12000, 50)
        self.assertEqual(self.device.method_calls, [
            call.write_registers(0x102, [0, 12000]),
            call.write_register(0x104, 50, functioncode=6),
            call.write_register(0x105, 25, functioncode=6),
            call.write_register(0x106, 60, functioncode=6),
            call.write_register(0x107, 60, functioncode=6),
            call.write_register(0x108, 1, functioncode=6)])
        self.device.reset_mock()
        self.link.clear_alarm()
        self.assertEqual(self.device.method_calls, [call.write_register(0x110, 1, functioncode=6)])


class GripperTest(unittest.TestCase):
    """Simulate a 50 Hz Xbox input with an independently sampled gripper."""

    def setUp(self):
        """Start with valid position feedback, a disconnected pad and no writes."""
        self.now = 1.
        self.link = Mock()
        self.link.feedback.return_value = IDLE
        self.link.limits.return_value = (0, 1000)
        self.session = GripperSession(SETTINGS, "unused", "max", channel=lambda port: self.link,
                                      clock=lambda: self.now)
        self.session.observe()

    def step(self, keys=(), lt=0., rt=0., count=1, age=0., single=True, stick=0.):
        """Advance both streams, optionally injecting a second or delayed source."""
        for _ in range(count):
            self.now += .02
            axes = (stick, 0., 0., 0., lt, rt)
            buttons = [int(i in keys) for i in range(15)]
            self.session.receive(axes, buttons, self.now-age, single)
            self.session.observe()
        return self.session.snapshot()["state"]

    def authorize(self):
        """Complete a neutral hold, release it and arm a fresh LB gesture."""
        self.step()
        self.step([MENU, X], count=27)
        self.assertEqual(self.step(), "ready")
        self.assertEqual(self.step([LB], count=2), "select")
        self.link.move.assert_not_called()

    def test_read_only(self):
        """Allow neither arm commands nor mixed, short or unarmed requests."""
        self.step()
        self.step([MENU, A], count=90)
        self.step()
        self.step([MENU, X], count=25)
        self.step()
        self.step([LB])
        self.assertEqual(self.step([LB], rt=1.), "locked")
        self.session.direction = "observe"
        self.step()
        self.step([MENU, X], count=90)
        self.step()
        self.step([LB])
        self.assertEqual(self.step([LB], rt=1.), "observe")
        self.session.close()
        self.link.move.assert_not_called()
        self.link.stop.assert_not_called()

    def test_endpoint_and_readback(self):
        """Require a second fresh sample to trigger and suppress repeats until release."""
        self.authorize()
        self.assertEqual(self.step([LB], rt=.7), "confirm")
        self.link.move.assert_not_called()
        self.assertEqual(self.step([LB], rt=.7, count=5), "moving")
        self.link.feedback.return_value = replace(IDLE, position=0)
        self.assertEqual(self.step([LB], rt=.7, count=25), "reached")
        self.link.move.assert_called_once_with(0, 10)
        self.link.stop.assert_not_called()
        self.assertEqual(self.session.events[0][1:], ("reached", 0))
        self.step([LB], count=2)
        self.step([LB], lt=.9, count=2)
        self.link.move.assert_called_with(1000, 10)
        self.assertEqual(self.link.move.call_count, 2)

    def test_repeat_with_lb_held(self):
        """Allow either direction after one neutral sample without cycling LB."""
        self.authorize()
        for lt, rt in [(0., 1.), (0., 1.), (1., 0.), (0., 1.)]:
            self.assertEqual(self.step([LB], lt=lt, rt=rt, count=8), "moving")
            self.assertEqual(self.step([LB]), "select")
        self.assertEqual(self.link.move.call_args_list,
                         [call(0, 10), call(0, 10), call(1000, 10), call(0, 10)])
        self.assertEqual(self.link.stop.call_count, 4)

    def test_partial_release(self):
        """Resume above threshold and reverse without a full trigger release."""
        self.authorize()
        self.step([LB], rt=1., count=5)
        self.assertEqual(self.step([LB], rt=.4), "select")
        self.step([LB], rt=.8, count=6)
        self.step([LB], lt=1., count=6)
        self.assertEqual(self.link.stop.call_count, 2)
        self.assertEqual(self.link.move.call_args_list, [call(0, 10), call(0, 10), call(1000, 10)])

    def test_trigger_before_lb(self):
        """Stop on LB release and resume a held trigger on a new LB press."""
        self.authorize()
        for _ in range(2):
            self.step(rt=.9)
            self.step([LB], rt=.9, count=9)
        self.assertEqual(self.link.move.call_args_list, [call(0, 10), call(0, 10)])
        self.link.stop.assert_called_once_with()
        self.step([LB], lt=.8, rt=.9, count=5)
        self.assertEqual(self.link.stop.call_count, 2)
        self.assertEqual(self.link.move.call_count, 2)

    def test_stop_failure_requires_authorization(self):
        """Reject subsequent trigger presses when stopping was not acknowledged."""
        self.authorize()
        self.step([LB], rt=1., count=5)
        self.link.stop.side_effect = OSError("Lost stop reply.")
        self.step([LB], count=3)
        self.assertEqual(self.step([LB], lt=1., count=6), "locked")
        self.link.move.assert_called_once_with(0, 10)

    def test_open_at_minimum(self):
        """Reverse direction only when explicitly specified and clamp at the limit."""
        self.session.direction = "min"
        self.link.feedback.return_value = replace(IDLE, position=17)
        self.authorize()
        self.step([LB], lt=1., count=2)
        self.link.move.assert_called_once_with(0, 10)

    def test_full_stroke(self):
        """Keep one endpoint command active across more than two seconds of progress."""
        self.session.direction = "min"
        self.session.speed = 50
        self.session.limits = self.link.limits.return_value = (0, 12000)
        self.authorize()
        self.step([LB], rt=1., count=2)
        for position in range(1500, 12001, 1500):
            self.link.feedback.return_value = replace(IDLE, position=position)
            self.step([LB], rt=1., count=25)
        self.link.move.assert_called_once_with(12000, 50)
        self.link.stop.assert_not_called()
        self.assertEqual(self.session.events[0][1:], ("reached", 12000))

    def test_endstop(self):
        """Avoid writes at the selected endpoint."""
        self.link.feedback.return_value = replace(IDLE, position=1000)
        self.authorize()
        self.step([LB], lt=1., count=12)
        self.link.move.assert_not_called()

    def test_invalid_gestures(self):
        """Reject simultaneous triggers, incomplete pulls and arm shortcuts."""
        self.assertEqual(self.step(stick=.5), "locked")
        self.authorize()
        self.step([LB], lt=.9, rt=.7)
        self.step([LB], rt=1.)
        self.step()
        self.step([LB], lt=.9)
        self.step()
        self.step([LB])
        self.step([LB], rt=.5)
        self.step([LB], rt=.5, stick=.2)
        self.step([LB, A], lt=.8)
        self.link.move.assert_not_called()

    def test_slow_move(self):
        """Process a fresh held sample before running another slow serial poll."""
        self.authorize()

        def delay(seconds):
            """Advance time while a simulated RTU transaction occupies the callback."""
            self.now += seconds

        self.link.move.side_effect = lambda target, speed: delay(.085)
        self.link.feedback.side_effect = lambda: delay(.045) or IDLE
        self.session.last_read = self.now
        self.session.next_read = self.now + .04
        self.assertEqual(self.step([LB], rt=.8, age=.015), "confirm")
        self.assertEqual(self.step([LB], rt=.8), "moving")
        self.link.move.assert_called_once_with(0, 10)

    def test_cancel_selected(self):
        """Release between endpoint selection and trigger without sending either action."""
        self.authorize()
        self.step([LB], lt=.8)
        self.step()
        self.link.move.assert_not_called()
        self.link.stop.assert_not_called()

    def once(self):
        """Arm the one-shot mode using a simulated 120D range and open endpoint."""
        self.link.limits.return_value = (0, 12000)
        self.session = GripperSession(SETTINGS, "unused", "min", mode="once",
                                      channel=lambda port: self.link, clock=lambda: self.now)
        self.session.observe()
        self.authorize()

    def test_once_release(self):
        """Consume a single trigger edge and never stop or queue a reversal on release."""
        self.once()
        self.assertEqual(self.step([LB], rt=.8), "moving")
        self.step([LB])
        self.step()
        self.step([LB])
        self.step([LB], lt=1., count=10)
        self.link.move.assert_called_once_with(12000, 10)
        self.link.stop.assert_not_called()
        self.link.feedback.return_value = replace(IDLE, position=12000)
        self.step([LB], lt=1., count=10)
        self.link.move.assert_called_once_with(12000, 10)
        self.step()
        self.step([LB], count=2)
        self.step([LB], lt=.8)
        self.step(lt=.8)
        self.step()
        self.link.move.assert_called_with(0, 10)
        self.link.stop.assert_not_called()
        self.step([B])
        self.link.stop.assert_called_once_with()
        self.assertFalse(self.session.control)

    def test_once_input_loss(self):
        """Retain the watchdog after releasing the initiating buttons."""
        self.once()
        self.step([LB], rt=1.)
        self.step()
        self.now += .16
        self.session.observe()
        self.link.stop.assert_called_once_with()
        self.assertFalse(self.session.control)

    def test_once_alarm(self):
        """Stop on a reported alarm even after the operator has released the trigger."""
        self.once()
        self.step([LB], rt=1.)
        self.alarm()
        self.link.stop.assert_called_once_with()
        self.assertFalse(self.session.control)

    def test_once_held(self):
        """Do not repeat a move when the initiating chord remains held at arrival."""
        self.once()
        self.step([LB], rt=1., count=8)
        self.link.feedback.return_value = replace(IDLE, position=12000)
        self.step([LB], rt=1., count=20)
        self.link.move.assert_called_once_with(12000, 10)
        self.link.stop.assert_not_called()

    def test_stop_sources(self):
        """Stop once on LB release, trigger release, mixed input, B or input loss."""
        for keys, kwargs in [([], dict(rt=.8)), ([LB], {}), ([LB], dict(lt=.8, rt=.8)),
                             ([B], {}), ([LB], dict(rt=.8, age=.2)), ([LB], dict(rt=.8, single=False))]:
            with self.subTest(keys=keys, kwargs=kwargs):
                self.setUp()
                self.authorize()
                self.step([LB], rt=.8, count=2)
                self.step(keys, **kwargs)
                self.session.close()
                self.link.stop.assert_called_once_with()

    def test_timeout(self):
        """Revoke on a missing gamepad stream even without a callback."""
        self.authorize()
        self.step([LB], lt=1., count=2)
        self.now += .16
        self.session.observe()
        self.assertFalse(self.session.control)
        self.link.stop.assert_called_once_with()
        self.assertEqual(self.step([LB], lt=1.), "locked")

    def test_drop_warning(self):
        """Keep authorization and ongoing motion until the operator releases LB."""
        self.authorize()
        self.step([LB], rt=1., count=3)
        self.link.feedback.return_value = replace(IDLE, alarm_b=0x1000)
        self.assertEqual(self.step([LB], rt=1., count=15), "moving")
        snapshot = self.session.snapshot()
        self.assertTrue(snapshot["drop_warning"])
        self.assertTrue(snapshot["control"])
        self.assertEqual(snapshot["feedback"]["alarm_b"], 0x1000)
        self.assertEqual(sum(e[1] == "drop_warning" for e in snapshot["events"]), 1)
        self.link.stop.assert_not_called()
        self.step()
        self.link.stop.assert_called_once_with()
        self.link.clear_alarm.assert_not_called()
        self.link.feedback.return_value = IDLE
        self.step(count=10)
        self.assertFalse(self.session.snapshot()["drop_warning"])

    def test_drop_with_overspeed(self):
        """Allow authorization with a warning but stop on any additional alarm."""
        self.link.feedback.return_value = replace(IDLE, alarm_b=0x1000)
        self.step(count=10)
        self.authorize()
        self.step([LB], rt=1., count=3)
        self.link.move.assert_called_once_with(0, 10)
        self.link.feedback.return_value = replace(IDLE, alarm_b=0x1000, alarm_a=8)
        self.assertEqual(self.step([LB], rt=1., count=10), "alarm")
        self.link.stop.assert_called_once_with()
        self.assertFalse(self.session.control)
        self.step(count=10)
        self.step([MENU, L3], count=27)
        self.link.clear_alarm.assert_called_once_with()
        self.link.feedback.return_value = replace(IDLE, alarm_b=0x1000)
        self.assertEqual(self.step(count=10), "locked")
        self.assertTrue(self.session.snapshot()["drop_warning"])
        self.assertFalse(self.session.control)

    def test_bad_feedback(self):
        """Revoke control for alarms, homing, disabled drives and invalid positions."""
        self.authorize()
        self.step([LB], rt=1., count=2)
        for change, state in [({"alarm_a": 1}, "alarm"), ({"alarm_b": 0x1001}, "alarm"),
                              ({"status": 1}, "disabled"), ({"homing": 1}, "homing"),
                              ({"position": 1001}, "range")]:
            self.link.feedback.return_value = replace(IDLE, **change)
            self.assertEqual(self.step(count=8), state)
            self.assertFalse(self.session.control)
        self.link.stop.assert_called_once_with()

    def test_lost_reply(self):
        """Prevent replay and clear stale values after uncertain trigger delivery."""
        self.authorize()
        self.link.move.side_effect = OSError("No reply.")
        self.assertEqual(self.step([LB], rt=.8, count=2), "feedback")
        self.assertIsNone(self.session.snapshot()["feedback"])
        self.assertEqual(self.session.fault, "unknown")
        self.assertEqual(self.step([LB], rt=.8, count=60), "locked")
        self.link.move.assert_called_once_with(0, 10)
        self.link.stop.assert_called_once_with()

    def test_profile_change(self):
        """Allow no motion after a changed range."""
        self.authorize()
        self.step()
        self.link.limits.return_value = (0, 900)
        self.step([LB])
        self.step([LB], rt=1., count=3)
        self.assertEqual(self.session.fault, "prepare")
        self.link.move.assert_not_called()

    def test_stalled(self):
        """Stop and revoke a step that never reaches the requested position."""
        self.authorize()
        self.step([LB], lt=1., count=110)
        self.assertEqual(self.session.fault, "timeout")
        self.link.stop.assert_called_once_with()
        self.assertFalse(self.session.control)

    def test_torque_then_alarm_then_disconnect(self):
        """Keep historical position and alarm codes separate from invalid live values."""
        self.authorize()
        self.step([LB], rt=.9, count=2)
        self.link.feedback.return_value = replace(IDLE, status=0x803c, position=492)
        self.step([LB], rt=.9, count=5)
        self.assertEqual(self.session.snapshot()["state"], "torque_stop")
        self.assertTrue(self.session.control)
        self.assertEqual(self.session.fault, "")
        self.link.stop.assert_called_once_with()
        self.link.feedback.return_value = replace(IDLE, alarm_b=0x1001, position=480)
        self.assertEqual(self.step(count=15), "alarm")
        self.link.feedback.side_effect = OSError("No response.")
        self.assertEqual(self.step(count=10), "feedback")
        snapshot = self.session.snapshot()
        self.assertIsNone(snapshot["feedback"])
        events = [entry[1:] for entry in snapshot["events"]]
        self.assertIn(("torque", (492, 0)), events)
        self.assertEqual(events.count(("alarm", (0, 0x1001, 480))), 1)
        self.assertFalse(self.session.control)

    def test_partial_feedback(self):
        """Treat incomplete reads as a hard loss of motion authority."""
        self.authorize()
        self.step([LB], rt=.8, count=2)
        self.link.feedback.side_effect = IncompleteFeedback("Missing position.")
        self.assertEqual(self.step([LB], rt=.8, count=4), "partial")
        self.assertFalse(self.session.control)
        self.assertIsNone(self.session.snapshot()["feedback"])
        self.link.stop.assert_called_once_with()

    def alarm(self):
        """Present a confirmed stationary overspeed alarm with all controls released."""
        self.link.feedback.return_value = replace(IDLE, alarm_a=8)
        self.assertEqual(self.step(count=10), "alarm")

    def test_alarm_reset(self):
        """Require deliberate input and a subsequent clean read before success."""
        self.authorize()
        self.alarm()
        self.step([MENU])
        self.assertEqual(self.step([MENU, L3], count=25), "reset_hold")
        self.link.clear_alarm.assert_not_called()
        self.assertEqual(self.step([MENU, L3], count=2), "reset_pending")
        self.link.clear_alarm.assert_called_once_with()
        self.link.feedback.return_value = IDLE
        self.assertEqual(self.step(count=10), "locked")
        self.assertEqual(self.session.events[0][1], "cleared")
        self.assertFalse(self.session.control)
        self.link.move.assert_not_called()

    def test_no_automatic_reset_retry(self):
        """Require release after an unsuccessful or unconfirmed reset."""
        self.alarm()
        self.step([MENU, L3], count=270)
        self.assertEqual(self.session.fault, "reset_failed")
        self.link.clear_alarm.assert_called_once_with()
        self.step()
        self.link.clear_alarm.side_effect = OSError("No reply.")
        self.step([MENU, L3], count=220)
        self.assertEqual(self.session.fault, "reset_unknown")
        self.assertEqual(self.link.clear_alarm.call_count, 2)

    def test_reset_interlocks(self):
        """Ignore reset in observation, during motion, without faults and on mixed input."""
        self.step()
        self.step([MENU, L3], count=110)
        self.alarm()
        for changes in ({"speed": 5}, {"homing": 1}):
            self.link.feedback.return_value = replace(IDLE, alarm_a=8, **changes)
            self.step(count=10)
            self.step([MENU, L3], count=110)
        self.alarm()
        self.step([MENU, L3], count=110, rt=.8)
        self.step()
        self.step([MENU, L3], count=20)
        self.step([MENU, L3], single=False)
        self.step([MENU, L3], count=110)
        self.session.direction = "observe"
        self.step()
        self.step([MENU, L3], count=110)
        self.link.clear_alarm.assert_not_called()

    def test_alarm_changes_during_hold(self):
        """Discard the previous hold when a new alarm replaces the original one."""
        self.alarm()
        self.step([MENU, L3], count=20)
        self.link.feedback.return_value = replace(IDLE, alarm_a=1)
        self.step([MENU, L3], count=115)
        self.link.clear_alarm.assert_not_called()

    def test_exit(self):
        """Retain the exit shortcut even during a serial outage."""
        self.link.feedback.side_effect = OSError("No response.")
        self.step(count=8)
        self.step([MENU, B], count=95)
        self.assertFalse(self.session.stopping)
        self.step([MENU, B], count=10)
        self.assertTrue(self.session.stopping)
        self.link.stop.assert_not_called()


class LinkedTest(unittest.TestCase):
    """Exercise the arm input gate with a simulated independent serial loop."""

    def setUp(self):
        """Use the real open-at-minimum orientation without attaching a device."""
        self.now = 1.
        self.link = Mock()
        self.link.feedback.return_value = IDLE
        self.link.limits.return_value = (0, 12000)
        self.worker = LinkedGripper(GripperSession(
            SETTINGS, "unused", "min", channel=lambda port: self.link, clock=lambda: self.now))
        self.worker._poll()

    def step(self, lb=False, lt=0., rt=0., count=5):
        """Forward one validated arm sample every 20 ms."""
        for _ in range(count):
            self.now += .02
            self.worker.submit(self.now, lb, lt, rt)
            self.worker._poll()

    def test_preloaded_trigger(self):
        """Accept either order in the serial worker after a released LB sample."""
        self.step(rt=1.)
        self.link.move.assert_not_called()
        self.step(True, rt=1., count=10)
        self.step(rt=1., count=1)
        self.step(True, rt=1., count=10)
        self.link.stop.assert_called_once_with()
        self.assertEqual(self.link.move.call_args_list, [call(12000, 10), call(12000, 10)])

    def test_reverse_after_torque(self):
        """Hold RT without repeats and reverse with LB held after closing contact."""
        self.step()
        self.step(True, rt=1., count=10)
        self.link.feedback.return_value = replace(IDLE, status=0x803c, position=6667)
        self.step(True, rt=1., count=10)
        self.link.feedback.return_value = replace(IDLE, status=0x803c, position=6758, alarm_b=0x1000)
        self.step(True, rt=1., count=20)
        self.assertEqual(self.worker.status()["state"], "torque_stop")
        self.link.stop.assert_called_once_with()
        self.link.move.assert_called_once_with(12000, 10)
        self.step(True, lt=1., count=10)
        self.assertTrue(self.worker.status()["control"])
        self.assertEqual(self.worker.status()["state"], "moving")
        self.link.feedback.return_value = replace(IDLE, status=0x803c, position=0)
        self.step(True, lt=1., count=10)
        self.assertEqual(self.worker.status()["state"], "reached")
        self.link.stop.assert_called_once_with()
        self.assertEqual(self.link.move.call_args_list, [call(12000, 10), call(0, 10)])

    def test_failed_contact_stop(self):
        """Keep the write gate closed when the stop result is unknown."""
        self.step()
        self.step(True, rt=1., count=10)
        self.link.stop.side_effect = OSError("No reply.")
        self.link.feedback.return_value = replace(IDLE, status=0x803c)
        self.step(True, rt=1.)
        self.step()
        self.step(True, lt=1.)
        self.assertFalse(self.worker.status()["control"])
        self.assertEqual(self.worker.status()["fault"], "unknown")
        self.link.move.assert_called_once_with(12000, 10)

    def test_contact_blocks_later_closing_samples_only(self):
        """Hold at contact until a recorded position actually opens the fingers."""
        self.step()

        def follow(target):
            """Feed one repeated replay destination through the serial worker."""
            for _ in range(4):
                self.now += .02
                self.worker.submit(self.now, True, 0., 0., target)
                self.worker._poll()

        follow(7000)
        self.link.feedback.return_value = replace(IDLE, status=0x803c, position=6500)
        for target in (7000, 8000, 12000, 6500):
            follow(target)
        self.assertEqual(self.worker.status()["state"], "torque_stop")
        self.link.stop.assert_called_once_with()
        self.link.move.assert_called_once_with(7000, 10)
        follow(6499)
        self.assertEqual(self.link.move.call_args_list, [call(7000, 10), call(6499, 10)])
        self.link.feedback.return_value = replace(IDLE, status=0x803c, position=6499)
        follow(6499)
        self.assertEqual(self.worker.status()["state"], "reached")

    def test_replay_position_ack(self):
        """Ignore the old arrival bit, then remember the new target despite drift."""
        self.step()

        def follow(position):
            """Poll a stationary drive with the arrival bit set."""
            self.link.feedback.return_value = replace(IDLE, position=position)
            for _ in range(4):
                self.now += .02
                self.worker.submit(self.now, True, 0., 0., 11070)
                self.worker._poll()

        follow(500)
        self.assertIsNone(self.worker.status()["reached_target"])
        follow(11069)
        self.assertEqual(self.worker.status()["reached_target"], 11070)
        follow(11068)
        self.assertEqual(self.worker.status()["reached_target"], 11070)
        self.link.move.assert_called_once_with(11070, 10)
        self.worker.inhibit()
        self.worker._poll()
        self.assertIsNone(self.worker.status()["reached_target"])

    def test_retarget_during_replay(self):
        """Forward changing samples without waiting for zero speed or losing contact feedback."""
        self.step()
        self.link.feedback.return_value = replace(IDLE, position=520, speed=30, status=0x8000)
        for target in (550, 600, 650, 700):
            if target == 650:
                self.link.feedback.return_value = replace(IDLE, position=540, status=0x803c)
            self.now += .03
            self.worker.submit(self.now, True, 0., 0., target)
            self.worker._poll()
        self.assertEqual(self.link.move.call_args_list, [call(t, 10) for t in (550, 600, 650)])
        self.link.stop.assert_called_once_with()
        self.assertEqual(self.worker.status()["state"], "torque_stop")

    def test_replay_slow_serial(self):
        """Preserve authorization across slow writes, reads and unchanged feedback."""
        self.step()

        def slow_read():
            """Simulate a delayed Modbus response with a stationary encoder."""
            self.now += .35
            return IDLE

        self.link.feedback.side_effect = slow_read
        for target in (600, 700, 700, 700, 700, 700, 700, 700):
            self.now += .2
            self.worker.submit(self.now, True, 0., 0., target)
            self.worker._poll()
            stamp, report = self.worker.report
            self.worker.report = stamp - .4, report
            self.assertEqual(self.worker.status()["state"], "moving")
        self.assertEqual(self.link.move.call_args_list, [call(600, 10), call(700, 10)])
        self.worker.inhibit()
        self.worker._poll()
        self.link.stop.assert_called_once_with()
        self.assertFalse(self.worker.status()["control"])

    def test_replay_serial_error(self):
        """Revoke on an actual serial error even during playback."""
        self.step()
        self.link.feedback.side_effect = OSError("No reply.")
        self.now += .02
        self.worker.submit(self.now, True, 0., 0., 800)
        self.worker._poll()
        self.assertFalse(self.worker.status()["control"])
        self.link.stop.assert_called_once_with()

    def test_recorded_opening(self):
        """Deliver one intermediate target until the measured position is reached."""
        self.step()
        for _ in range(10):
            self.now += .02
            self.worker.submit(self.now, True, 0., 0., 6780)
            self.worker._poll()
        self.link.move.assert_called_once_with(6780, 10)
        self.worker.inhibit()
        self.worker._poll()
        self.link.stop.assert_called_once_with()

    def test_follow_arm(self):
        """Reject a held start and accept repeated triggers with a continuous LB."""
        self.step(True, rt=1.)
        self.link.move.assert_not_called()
        self.step()
        self.step(True)
        self.step(True, rt=1.)
        self.step(True)
        self.step(True, lt=1.)
        self.assertEqual(self.link.move.call_args_list, [call(12000, 10), call(0, 10)])
        self.link.stop.assert_called_once_with()
        self.worker.inhibit()
        self.worker._poll()
        self.assertEqual(self.link.stop.call_count, 2)
        self.assertFalse(self.worker.status()["control"])
        self.step(True, rt=1.)
        self.assertEqual(self.link.move.call_count, 2)

    def test_read_only(self):
        """Read position without authorizing or clearing a fault in preview."""
        self.worker.session.direction = "observe"
        self.step()
        self.step(True)
        self.step(True, rt=1.)
        self.assertEqual(self.worker.status()["feedback"]["position"], 500)
        self.link.move.assert_not_called()
        self.link.stop.assert_not_called()
        self.link.clear_alarm.assert_not_called()

    def test_missed_release(self):
        """Stop even if a release was overwritten during a serial transaction."""
        self.step()
        self.step(True)
        self.step(True, rt=1.)
        self.worker.submit(self.now+.01, True, 0., 0.)
        self.step(True, rt=1.)
        self.link.stop.assert_called_once_with()
        self.link.move.assert_called_once_with(12000, 10)

    def test_no_new_arm_sample(self):
        """A stalled arm loop cannot keep the last movement alive."""
        self.step()
        self.step(True)
        self.step(True, rt=1.)
        self.now += .2
        self.worker._poll()
        self.link.stop.assert_called_once_with()
        self.assertFalse(self.worker.status()["control"])
