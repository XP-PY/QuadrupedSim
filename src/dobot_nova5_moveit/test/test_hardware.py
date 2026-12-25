"""Exercise hardware interlocks offline, without a ROS graph, motors or a network."""

import json
import math
import time
from importlib.util import find_spec
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import yaml

from dobot_nova5_moveit.teleoperation import JOINTS, alarms
from dobot_nova5_moveit.teleoperation.dashboard import AlarmChannel, Dashboard, Rejected, SERVO_P_PERIOD
from dobot_nova5_moveit.teleoperation.guard import (
    ArmModel, FEEDBACK_TIMEOUT, HARDWARE_LIMITS, Interlock, MAX_ANGULAR, MAX_LINEAR, MotionStop, SERVO_INPUT_TIMEOUT,
    START_PERCENT, StopCheck, TeachExit,
    check_positions, check_step, joint_limit, target_positions,
)
from dobot_nova5_moveit.teleoperation.mapping import A, B, LB, L3, MENU, RB, VIEW, X, Y, GamepadActions, Teleop
from dobot_nova5_moveit.teleoperation.singularity import (
    condition_limits, flange_condition, shoulder_distance_mm,
)

ZERO = (0.,) * 6
LIMITS = tuple((-high, high) for high in (6.28, 3.14, 2.79, 6.28, 6.28, 6.28))
ALARM = dict(id=1, mode="算法错误", timestamp=123, description="预处理规划位置接近肩奇异点,目标点位:[pose]")
ESTOP = dict(id=1537, mode="安全控制器错误", date="2026-01-20", time="12:23:41", description="急停按钮被拍下")


def point(**kwargs):
    """Build a position-only Servo sample, allowing individual fields to be corrupted."""
    fields = dict(positions=tuple(range(6)), velocities=[], accelerations=[], effort=[],
                  time_from_start=SimpleNamespace(sec=0, nanosec=25000000))
    return SimpleNamespace(**{**fields, **kwargs})


def joints(q1):
    """Return a six-axis vector with a single nonzero position in radians."""
    return (q1, *ZERO[1:])


class SingularityTest(unittest.TestCase):
    """Verify start inhibition without changing Servo's directional stop thresholds."""

    def setUp(self):
        """Read the same configuration files used by the hardware launch."""
        self.config = Path(__file__).resolve().parents[1] / "config/teleoperation"
        self.servo = yaml.safe_load((self.config / "servo.yaml").read_text(encoding="utf-8"))

    def test_directional_limits(self):
        """Reserve the approach-to-retreat interval for Servo's direction check."""
        self.assertEqual(condition_limits(self.servo), (17., 30., 43.))
        self.servo["leaving_singularity_threshold_multiplier"] = 1.5
        self.assertEqual(condition_limits(self.servo), (17., 30., 36.5))
        for bad in (0., math.nan, math.inf):
            self.servo["leaving_singularity_threshold_multiplier"] = bad
            with self.assertRaises(ValueError):
                condition_limits(self.servo)

    def test_release_before_retry(self):
        """Discard blocked stick input until an entirely new neutral LB press."""
        pad = Teleop(yaml.safe_load((self.config / "xbox.yaml").read_text(encoding="utf-8")))
        buttons = [0] * 15
        pad.receive(ZERO, buttons, 0.)
        buttons[LB] = 1
        pad.receive(ZERO, buttons, .02)
        pad.receive(joints(.7), buttons, .04)
        self.assertEqual(pad.tick(.04, "ADJUST POSE"), ("ADJUST POSE", ZERO))
        pad.receive(joints(.7), buttons, .06)
        self.assertEqual(pad.tick(.06), ("RELEASE LB", ZERO))
        buttons[LB] = 0
        pad.receive(ZERO, buttons, .08)
        buttons[LB] = 1
        pad.receive(ZERO, buttons, .10)
        pad.receive(joints(.7), buttons, .12)
        self.assertTrue(any(pad.tick(.12)[1]))

    @unittest.skipUnless(find_spec("numpy") and find_spec("PIL"), "Requires the viewer dependencies.")
    def test_linked_gripper_readout(self):
        """Distinguish observed feedback from pending and granted linked control."""
        from dobot_nova5_moveit.teleoperation import panel

        report = dict(feedback={"position": 123}, limits=[0, 12000])
        for state, label in (("observe", "只读预检"), ("locked", "等待联动"), ("ready", "就绪")):
            report.update(state=state, control=state == "ready")
            self.assertEqual(panel.gripper_readout(report), (label, 123, 0, 12000, False))

    @unittest.skipUnless(find_spec("numpy") and find_spec("PIL"), "Requires the viewer dependencies.")
    def test_pose_readout(self):
        """Keep singularities distinguishable from directional stops at every boundary."""
        from dobot_nova5_moveit.teleoperation import panel

        self.assertEqual(panel.pose_readout(math.inf, None, ZERO, 0.)[0], 0)
        limits = condition_limits(self.servo)
        for condition, level in ((16.99, 0), (17., 1), (30., 2), (42.99, 2), (43., 3), (math.inf, 3)):
            data = panel.pose_readout(condition, limits, ZERO, 19.5)
            self.assertEqual(data[0], level)
            if condition == 42.99:
                self.assertIn("42.9", data[1])
        try:
            panel.font(12)
        except RuntimeError:
            self.skipTest("Rendering requires fonts-noto-cjk.")
        ui = panel.Layout(960, 680)
        for reading in (None, data):
            image = panel.scene_title(ui.center, ui.title, "live", reading)
            self.assertEqual(image.size, (ui.center, ui.title))

    @unittest.skipUnless(find_spec("mujoco"), "Requires the teleoperation MuJoCo environment.")
    def test_wrist_and_shoulder(self):
        """Recover the recorded singularity even with the elbow bent nearly 97 degrees."""
        scene = Path(__file__).resolve().parents[3] / "sim/robots/dobot_nova5/scene.xml"
        arm = ArmModel(scene)
        low, high, stop = condition_limits(self.servo)

        def estimate(shoulder, wrist):
            """Return a model-only condition number for the two varying joints in degrees."""
            arm.pose([math.radians(x) for x in (-.603, shoulder, 96.903, -50.624, wrist, -.21)])
            return flange_condition(arm.model, arm.data)

        self.assertGreater(estimate(-41.226, .339), 2500)
        self.assertAlmostEqual(shoulder_distance_mm(arm.data), 19.5, delta=.1)
        self.assertGreater(estimate(-41.226, 45), stop)
        self.assertGreater(estimate(-15, .339), stop)
        self.assertTrue(high < estimate(-15, 10) < stop)
        self.assertTrue(low < estimate(-15, 20) < high)
        self.assertLess(estimate(-15, 45), low)
        self.assertGreater(shoulder_distance_mm(arm.data), 250)


@unittest.skipUnless(find_spec("rclpy") and find_spec("mujoco"), "Requires ROS and MuJoCo imports.")
class ServoStreamTest(unittest.TestCase):
    """Exercise the hardware preview loop without constructing a ROS node."""

    def test_linked_gripper_gate(self):
        """Forward simultaneous stick and trigger input only during owned live operation."""
        from dobot_nova5_moveit.teleoperation import hardware

        config = Path(__file__).resolve().parents[1] / "config/teleoperation/xbox.yaml"
        pad = Teleop(yaml.safe_load(config.read_text(encoding="utf-8")))
        node = hardware.Hardware.__new__(hardware.Hardware)
        vars(node).update(pad=pad, live=True, gripper=Mock(), grip_sample=None, continuous_servop=False,
                          dashboard=SimpleNamespace(owned=True),
                          disable_requested=False, failure="", arm_deadline=None, stopping=False,
                          stop_check=None, teach_exit=None, resume_after=0., stopped_at=0.,
                          actions=GamepadActions(), exit_actions=GamepadActions(), speed=Mock(idle=True),
                          _halt=Mock(), _can_switch_frame=Mock(return_value=False))
        with patch.object(hardware, "message_age", return_value=0.):
            for stick, held, trigger in [(0., False, 0.), (0., True, 0.), (.6, True, .8)]:
                msg = SimpleNamespace(axes=(stick, 0., 0., 0., 0., trigger),
                                      buttons=[int(i == LB and held) for i in range(15)])
                node._joy(msg)
        self.assertEqual(pad.gripper_intent, "close")
        self.assertTrue(any(pad.direction))
        node._sync_gripper("ENABLED", pad.received)
        node.gripper.submit.assert_called_once_with(pad.received, True, 0., .8)
        for key, value in [("live", False), ("disable_requested", True), ("failure", "FAULT"),
                           ("teach_exit", True), ("dashboard", None), ("stop_check", True)]:
            with self.subTest(key=key), patch.object(node, key, value):
                node.gripper.reset_mock()
                node._sync_gripper("ENABLED", pad.received)
                node.gripper.inhibit.assert_called_once()
                node.gripper.submit.assert_not_called()
        node._sync_gripper("ENABLED", pad.received + 1.)
        node.gripper.submit.assert_not_called()

    def test_continuous_input_duration(self):
        """Allow long holds with fresh targets and stop a stalled stream."""
        from dobot_nova5_moveit.teleoperation import hardware

        node = hardware.Hardware.__new__(hardware.Hardware)
        vars(node).update(since=None, live=False, cartesian=True, pad=Mock(), _tool_motion=Mock(),
                          _show=Mock(), _halt=Mock())
        frame = SimpleNamespace(mode=4, velocity=ZERO)
        for now in (10., 40., 3009.999, 3010.):
            node.last_candidate_time = now
            node._motion(now, frame, joints(.005))
            node._tool_motion.assert_called_once()
            node._tool_motion.reset_mock()
        node._halt.assert_not_called()
        with self.assertRaisesRegex(MotionStop, "SERVO TIMEOUT"):
            node._motion(3010.2, frame, joints(.005))

    def test_idle_and_restart_after_release(self):
        """Keep Servo silent at rest and block held input across a stop."""
        from dobot_nova5_moveit.teleoperation import hardware

        config = Path(__file__).resolve().parents[1] / "config/teleoperation/xbox.yaml"
        pad = Teleop(yaml.safe_load(config.read_text(encoding="utf-8")))
        frame = SimpleNamespace(mode=4, enabled=False, velocity=ZERO, device_ms=12)
        node = hardware.Hardware.__new__(hardware.Hardware)
        vars(node).update(
            epoch=1, last_frame=frame, pad=pad, model=Mock(), started=Mock(), live=False,
            cartesian=False, continuous_servop=False, period=.025, start_limit=43., status=0, failure="",
            dashboard=None, teach_exit=None, disable_requested=False, arm_deadline=None,
            since=None, candidate=None, previous=None, stop_check=None, stop_hint="", next_stream=-math.inf,
            next_twist=-math.inf, _poll_servo=Mock(), _show=Mock(), _send_twist=Mock())

        def tick(now, lb=False, axes=ZERO):
            """Advance one control tick with a fresh, stationary feedback frame."""
            buttons = [0] * 15
            buttons[LB] = int(lb)
            pad.receive(axes, buttons, now)
            node.sample = (1, now, frame)
            node.status_time = now
            with patch.object(hardware.time, "monotonic", return_value=now), \
                    patch.object(hardware, "flange_condition", return_value=10.):
                node._tick()

        tick(0.)
        tick(.02, True)
        node._send_twist.assert_not_called()
        tick(.04, True, joints(.5))
        self.assertTrue(any(node._send_twist.call_args.args[0]))
        old_stamp = node.since
        node._point(point(), old_stamp)
        tick(.06)
        node._send_twist.assert_called_with()
        self.assertIsNone(node.candidate)
        ready = .06 + SERVO_INPUT_TIMEOUT + node.period
        self.assertAlmostEqual(node.next_stream, ready)
        tick(.08)
        tick(ready-.001, True)
        tick(ready+.01, True, joints(.5))
        self.assertIsNotNone(node.since)
        node._point(point(), old_stamp)
        self.assertIsNone(node.candidate)
        self.assertEqual(node._send_twist.call_count, 3)


@unittest.skipUnless(find_spec("rclpy") and find_spec("mujoco"), "Requires ROS and MuJoCo imports.")
class AfterFaultTest(unittest.TestCase):
    """Exercise the disarmed transition without a ROS graph or command socket."""

    def setUp(self):
        """Start immediately after a failed session with the transport closed."""
        from dobot_nova5_moveit.teleoperation import hardware

        self.hardware = hardware
        self.frame = SimpleNamespace(mode=4, enabled=False, velocity=ZERO, error=False)
        config = Path(__file__).resolve().parents[1] / "config/teleoperation/xbox.yaml"
        pad = Teleop(yaml.safe_load(config.read_text(encoding="utf-8")))
        self.node = hardware.Hardware.__new__(hardware.Hardware)
        vars(self.node).update(
            epoch=1, last_frame=self.frame, pad=pad, model=Mock(), live=True, cartesian=True,
            status=0, failure="NO FEEDBACK", last_fault="", dashboard=None, teach_exit=None, stop_hint="",
            continuous_servop=False,
            recovery=None, alarm_text="", label="", previous=None, limited=False,
            disable_requested=False, arm_deadline=None, since=None, stop_check=None,
            resume_after=1., stopped_at=-math.inf, next_stream=-math.inf, actions=GamepadActions(),
            speed=Mock(idle=False), exit_actions=GamepadActions(), address="localhost", _show=Mock(), _motion=Mock(),
            _check_sources=Mock(), get_logger=Mock(), stopping=False)
        self.now = 1.
        replacement = patch.object(hardware, "Dashboard")
        self.addCleanup(replacement.stop)
        self.dashboard = replacement.start()
        self.dashboard.return_value.owned = False

    def tick(self, *keys, age=0., delay=0.):
        """Process one controller sample and one locally constructed pad message."""
        self.now += .02
        node = self.node
        node.sample = (1, self.now - delay, self.frame)
        msg = SimpleNamespace(axes=ZERO, buttons=[int(i in keys) for i in range(15)])
        with patch.object(self.hardware.time, "monotonic", return_value=self.now), \
                patch.object(self.hardware, "message_age", return_value=age):
            node._joy(msg)
            node._tick()
        return node._show.call_args.args[0]

    def test_fault_ends_motion_once(self):
        """Close the previous session before accepting new disabled feedback."""
        node = self.node
        channel = self.dashboard.return_value
        channel.owned = channel.moving = True
        node.dashboard = channel
        node.since, node.period, node._send_twist = 1, SERVO_P_PERIOD, Mock()
        with patch.object(self.hardware.time, "monotonic", return_value=self.now):
            node._release()
        self.assertEqual([call[0] for call in channel.method_calls], ["stop", "disable", "close"])
        self.assertIsNone(node.dashboard)
        self.assertIsNone(node.since)
        self.assertIsNone(node.stop_check)
        self.assertEqual(self.tick(LB), "RELEASE LB")
        self.assertEqual(self.tick(LB), "RELEASE LB")
        self.assertEqual(self.tick(), "MENU+A TO ARM")
        self.dashboard.assert_not_called()
        node._motion.assert_not_called()

    def test_verified_disable_returns_to_arm(self):
        """Require a new stationary, disabled measurement and a fresh neutral gamepad."""
        self.assertEqual(self.tick(delay=.03), "VERIFY DISABLE")
        self.frame.mode, self.frame.enabled = 5, True
        self.assertEqual(self.tick(), "VERIFY DISABLE")
        self.frame.mode, self.frame.enabled = 4, False
        self.frame.velocity = joints(math.radians(.2))
        self.assertEqual(self.tick(), "WAIT STILL")
        self.frame.velocity = ZERO
        self.assertEqual(self.tick(), "RELEASE LB")
        self.assertEqual(self.node.last_fault, "FEEDBACK GAP")
        self.assertEqual(self.node.failure, "")
        self.assertEqual(self.tick(), "MENU+A TO ARM")
        self.dashboard.assert_not_called()
        self.node._motion.assert_not_called()

    def test_held_enable_cannot_cross_fault(self):
        """Discard queued release samples and a held chord, then accept a new request."""
        self.node.failure = "TCP STEP"
        self.assertEqual(self.tick(MENU, A), "RELEASE LB")
        self.tick(age=.03)
        for _ in range(85):
            self.tick(MENU, A)
        self.assertEqual(self.node.last_fault, "TCP STEP")
        self.dashboard.assert_not_called()
        self.node._motion.assert_not_called()
        self.assertEqual(self.tick(), "MENU+A TO ARM")
        self.tick(MENU)
        for _ in range(80):
            self.tick(MENU, A)
        self.dashboard.assert_called_once_with("localhost")
        self.dashboard.return_value.enable.assert_called_once_with()
        self.node._motion.assert_not_called()

    def test_feedback_deadline(self):
        """Accept recent feedback beyond the former deadline, rejecting a 100 ms gap."""
        self.assertEqual(FEEDBACK_TIMEOUT, .1)
        self.now = 1.2
        self.assertEqual(self.tick(delay=.099), "RELEASE LB")
        with self.assertRaisesRegex(Interlock, "NO FEEDBACK"):
            self.tick(delay=.101)

    def test_disable_during_enable_without_viewer(self):
        """Honor only the queued B from a pending enable, with no window publisher."""
        node = self.node
        node.dashboard = self.dashboard.return_value
        node.dashboard.owned = True
        node.enable_started, node.resume_after, node.arm_deadline = .2, 1., 3.
        node.failure = ""
        self.tick(B, age=.9)
        node.dashboard.disable.assert_not_called()
        self.assertEqual(self.tick(B, age=.4), "DISABLE REQUEST")
        self.dashboard.return_value.disable.assert_called_once_with()
        self.assertIsNone(node.dashboard)
        node._motion.assert_not_called()

    def test_headless_exit(self):
        """Exit on a deliberate Menu+B hold without depending on a window callback."""
        self.tick()
        self.tick()
        for _ in range(105):
            self.tick(MENU, B)
        self.assertTrue(self.node.stopping)
        self.dashboard.assert_not_called()

    def test_recovery_without_original_socket(self):
        """Recover from a rejected disable and require a new enable gesture."""
        node = self.node
        node.failure = "DISABLE REPLY"
        vars(self.frame).update(mode=9, enabled=True, error=True, paused=False, inactive=True,
                                collision=False, unloaded=True, tcp=ZERO, safety_stops_released=True)
        with patch.object(alarms.AlarmReader, "poll", return_value=("Alarm", ALARM, True)), \
                patch.object(alarms, "AlarmChannel") as channel:
            for _ in range(25):
                self.tick()
            # Change simulated feedback immediately after the clear transaction.
            for _ in range(35):
                if self.tick(MENU, L3) == "CLEARING":
                    break
            channel.return_value.clear_error.assert_called_once_with()
            self.assertIsNone(node.dashboard)
            self.frame.mode, self.frame.error = 5, False
            for _ in range(25):
                self.tick(MENU, A)
            channel.return_value.disable_after_clear.assert_called_once_with()
            channel.return_value.close.assert_called_once_with()
            self.frame.mode, self.frame.enabled = 4, False
            for _ in range(85):
                self.tick(MENU, A)
            self.assertEqual(self.tick(), "MENU+A TO ARM")
            self.dashboard.assert_not_called()
            node._motion.assert_not_called()

    def test_button_final_feedback(self):
        """Abort a clear when a newer packet indicates a stop or stale feedback."""
        node = self.node
        vars(self.frame).update(mode=9, enabled=False, error=True, paused=False, inactive=True,
                                collision=False, unloaded=True, tcp=ZERO, safety_stops_released=True)
        node.recovery = alarms.AlarmRecovery("localhost", node.actions)
        node.recovery.identity = (ESTOP, False)
        node.actions.last = self.now
        with patch.object(self.hardware.time, "monotonic", return_value=self.now):
            node.sample = (1, self.now, self.frame)
            node._check_recovery(self.frame)
            for key, value in (("safety_stops_released", False), ("enabled", True), ("inactive", False)):
                latest = SimpleNamespace(**{**vars(self.frame), key: value})
                node.sample = (1, self.now, latest)
                with self.assertRaises(Interlock):
                    node._check_recovery(self.frame)
            node.sample = (1, self.now - .11, self.frame)
            with self.assertRaisesRegex(Interlock, "FEEDBACK GAP"):
                node._check_recovery(self.frame)
        self.dashboard.assert_not_called()

    def test_alarm_gesture_outside_alarm(self):
        """A recovery hold in normal operation or preview cannot open any channel."""
        with patch.object(alarms, "AlarmChannel") as channel, patch.object(alarms, "AlarmReader") as reader:
            for live in (True, False):
                self.node.live = live
                self.tick()
                self.tick()
                for _ in range(110):
                    self.tick(MENU, L3)
            self.frame.mode, self.frame.error = 9, True
            self.node.model.measure.side_effect = Interlock("ROBOT ALARM")
            with self.assertRaisesRegex(Interlock, "ROBOT ALARM"):
                self.tick()
            channel.assert_not_called()
            reader.assert_not_called()
            self.dashboard.assert_not_called()

    def test_unresolved_faults(self):
        """Do not clear the previous fault on missing data, alarm or conflicting input."""
        with self.assertRaisesRegex(Interlock, "NO FEEDBACK"):
            self.tick(delay=.101)
        self.node.model.measure.side_effect = Interlock("ROBOT ALARM")
        with self.assertRaisesRegex(Interlock, "ROBOT ALARM"):
            self.tick()
        self.node.model.measure.side_effect = None
        self.node._check_sources.side_effect = Interlock("CHECK ROS DOMAIN")
        with self.assertRaisesRegex(Interlock, "CHECK ROS DOMAIN"):
            self.tick()
        self.assertTrue(self.node.failure)
        self.dashboard.assert_not_called()
        self.node._motion.assert_not_called()


@unittest.skipUnless(find_spec("rclpy") and find_spec("mujoco"), "Requires ROS and MuJoCo imports.")
class MonitoredPauseTest(unittest.TestCase):
    """Run the real stop monitor with synthetic feedback and a mock command channel."""

    def setUp(self):
        """Simulate an owned ServoP session with one previously accepted point."""
        from dobot_nova5_moveit.teleoperation import hardware

        self.hardware = hardware
        config = Path(__file__).resolve().parents[1] / "config/teleoperation/xbox.yaml"
        pad = Teleop(yaml.safe_load(config.read_text(encoding="utf-8")))
        # Hardware overrides the simulator's 150 ms default at startup.
        pad.settings["input_timeout_s"] = .10
        pad.receive(ZERO, [0] * 15, .96)
        pad.receive(ZERO, [int(i == LB) for i in range(15)], .98)
        self.assertTrue(pad.enabled)
        self.frame = SimpleNamespace(mode=7, enabled=True, velocity=ZERO, position=ZERO,
                                     paused=False, error=False, collision=False, unloaded=True,
                                     tcp=(0., 0., 0., 0., 0., 0., 1.))
        model = ArmModel.__new__(ArmModel)
        model.limits = LIMITS
        model.pose = Mock(return_value=((0., 0., 0.), (1., 0., 0., 0.)))
        self.channel = Mock(owned=True, moving=True, stop_pending=True)
        self.channel.poll_stop.return_value = True
        self.node = hardware.Hardware.__new__(hardware.Hardware)
        vars(self.node).update(
            epoch=1, last_frame=self.frame, pad=pad, model=model, live=True, cartesian=True, stopping=False,
            status=0, failure="", dashboard=self.channel, teach_exit=None, period=SERVO_P_PERIOD, limited=False,
            recovery=None, alarm_text="", exit_actions=GamepadActions(), speed=Mock(idle=False),
            continuous_servop=False, previous_pose=None, pending_point=None,
            disable_requested=False, arm_deadline=None, since=1, stop_check=None, stop_hint="",
            resume_after=0., stopped_at=-math.inf, next_stream=-math.inf, actions=GamepadActions(),
            _show=Mock(), _motion=Mock(), _send_twist=Mock(), _check_sources=Mock(), get_logger=Mock())

    def tick(self, now, *, hand=True, hold=False):
        """Advance the controller with fresh feedback and optional absent inputs."""
        node = self.node
        node.sample = (1, now, self.frame)
        node.last_input = now if hand else now - .101
        if hand:
            buttons = [0] * 15
            buttons[LB] = int(hold)
            node.pad.receive(joints(.7) if hold else ZERO, buttons, now)
        with patch.object(self.hardware.time, "monotonic", return_value=now):
            node._tick()
        return node._show.call_args.args[0]

    def check_pause(self, **inputs):
        """Confirm a single Stop, continued feedback checks and no automatic restart."""
        self.tick(1., **inputs)
        self.assertIsNotNone(self.node.stop_check)
        self.assertEqual(self.tick(1.02, **inputs), "STOPPING")
        self.frame.mode = 5
        self.assertEqual(self.tick(1.08, **inputs), "RELEASE LB")
        self.assertIsNone(self.node.stop_check)
        self.frame.position = ZERO
        self.tick(1.10, hold=True)
        self.assertFalse(self.node.pad.enabled)
        self.node._motion.assert_not_called()
        self.assertEqual(self.tick(1.12), "READY")
        self.channel.stop.assert_called_once_with()
        self.channel.disable.assert_not_called()
        self.channel.close.assert_not_called()
        self.assertTrue(self.channel.owned)

    def test_gamepad_timeout(self):
        """Monitor Stop to completion without any further gamepad messages."""
        self.check_pause(hand=False)
        self.assertEqual(self.node.stop_hint, "")

    def test_no_input_at_stop_confirmation(self):
        """Drop LB when confirmation arrives after the last valid sample has expired."""
        self.input_tick(1., LB)
        self.input_tick(1.02, LB)
        self.frame.mode = 5
        self.assertEqual(self.tick(1.13, hand=False), "RELEASE LB")
        self.input_tick(1.15, LB)
        self.input_tick(1.17, LB, axes=joints(.5))
        self.node._motion.assert_not_called()

    def input_tick(self, now, *keys, axes=ZERO, age=0.):
        """Exercise the actual Xbox callback and stop monitor with one synthetic frame."""
        node = self.node
        node.sample = (1, now, self.frame)
        msg = SimpleNamespace(axes=axes, buttons=[int(i in keys) for i in range(15)])
        with patch.object(self.hardware.time, "monotonic", return_value=now), \
                patch.object(self.hardware, "message_age", return_value=age):
            node._joy(msg)
            node._tick()
        return node._show.call_args.args[0]

    def test_teach_gripper_and_record(self):
        """Record measured hand guidance and real serial-loop feedback without arm commands."""
        from dataclasses import replace
        from tempfile import TemporaryDirectory
        from dobot_nova5_moveit.teleoperation.gripper import GripperSession
        from dobot_nova5_moveit.teleoperation.gripper_rtu import Feedback
        from dobot_nova5_moveit.teleoperation.linked_gripper import LinkedGripper
        from dobot_nova5_moveit.teleoperation.recording import Recorder

        node = self.node
        node.since, node.grip_sample, node.label, node.last_report = None, None, "", 0.
        node.display, node.gripper_status = Mock(), Mock()
        node._show.side_effect = lambda label: self.hardware.Hardware._show(node, label)
        self.channel.moving = self.channel.stop_pending = False
        self.frame.mode = 5
        link = Mock()
        link.feedback.return_value = Feedback(0x8015, 0, 0, 0, 500, 0, 0)
        link.limits.return_value = (0, 12000)
        now = 1.
        node.gripper = LinkedGripper(GripperSession(
            node.pad.settings, "mock", "min", channel=lambda port: link, clock=lambda: now))
        node.gripper._poll()

        def tick(*keys, axes=ZERO, count=1):
            """Advance hand, serial and arm inputs at 50 Hz."""
            nonlocal now
            for _ in range(count):
                now += .02
                self.input_tick(now, *keys, axes=axes)
                node.gripper._poll()

        with TemporaryDirectory() as folder:
            node.recorder = Recorder(LIMITS, Mock(), folder)
            tick(count=5)
            tick(MENU, VIEW)
            tick()
            self.frame.mode = 6
            tick(count=6)
            self.assertEqual(node.label, "TEACH RECORDING")
            self.frame.position = joints(.2)
            self.frame.velocity = joints(.05)
            tick(LB, axes=(1., 0., 0., 0., 0., 1.), count=8)
            link.move.assert_called_once_with(12000, 10)
            link.feedback.return_value = replace(link.feedback.return_value, position=4321, status=0x803c)
            tick(LB, axes=(*ZERO[:5], 1.), count=6)
            tick(LB, count=4)
            tick(LB, axes=(*ZERO[:4], 1., 0.), count=6)
            self.assertEqual(link.move.call_args.args, (0, 10))
            self.assertTrue(any(row[1:] == (joints(.2), 4321) for row in node.recorder.data["samples"]))
            tick(count=5)
            tick(VIEW)
            for _ in range(100):
                if not node.recorder.saving:
                    break
                time.sleep(.005)
            self.assertIsNotNone(node.recorder.latest)
            tick()
            tick(RB)
            tick(RB, VIEW)
            self.assertIsNone(node.recorder.play)
            tick()
            tick(MENU, VIEW)
            tick()
            self.assertIsNotNone(node.recorder.data)
            self.frame.mode, self.frame.velocity = 5, ZERO
            node.previous_pose = (100.,) * 6
            tick(LB, axes=joints(.5), count=32)
            self.assertIsNotNone(node.teach_exit)
            tick(axes=(*ZERO[:5], 1.))
            self.assertIsNotNone(node.teach_exit)
            tick(count=5)
            self.assertIsNone(node.teach_exit)
            self.assertIsNone(node.previous_pose)
            self.assertEqual(node.label, "RECORDING")
            self.assertIsNotNone(node.recorder.data)
            node._motion.assert_not_called()
            self.channel.disable.assert_not_called()
            self.channel.enable.assert_not_called()
            self.channel.move.assert_not_called()
            self.channel.move_pose.assert_not_called()
            tick(LB, axes=joints(.5))
            node._motion.assert_called_once()

    def test_normal_teach_exit(self):
        """Recover a ready session at rest and accept B without resending enable."""
        node = self.node
        self.channel.moving = False
        node.since = None
        self.frame.mode = 6
        self.input_tick(1.)
        self.input_tick(1.02, B)
        self.channel.disable.assert_not_called()
        self.frame.mode = 5
        for i in range(30):
            state = self.input_tick(1.04+i*.02)
        self.assertEqual(state, "READY")
        self.assertIsNone(node.teach_exit)
        self.channel.enable.assert_not_called()
        self.channel.disable.assert_not_called()
        self.input_tick(1.68, B)
        self.channel.disable.assert_called_once_with()

    def test_teach_gap_never_resumes(self):
        """Keep the existing disable-only path after interrupted backdrive feedback."""
        node = self.node
        node.since = None
        self.channel.moving = False
        self.frame.mode = 6
        self.input_tick(1.)
        node._interrupt_teach()
        self.frame.mode = 5
        for i in range(35):
            state = self.input_tick(1.02+i*.02)
        self.assertEqual(state, "B TO DISABLE")
        self.input_tick(1.74, LB, axes=joints(.5))
        node._motion.assert_not_called()
        self.assertTrue(node.teach_exit.interrupted)

    def test_record_and_replay_linked(self):
        """Run Xbox, serial worker and MuJoCo checks against simulated device feedback."""
        from dataclasses import replace
        from tempfile import TemporaryDirectory
        from dobot_nova5_moveit.teleoperation.gripper import GripperSession
        from dobot_nova5_moveit.teleoperation.gripper_rtu import Feedback as Grip
        from dobot_nova5_moveit.teleoperation.linked_gripper import LinkedGripper
        from dobot_nova5_moveit.teleoperation.recording import Recorder

        node = self.node
        node.since, node.grip_sample, node.label, node.last_report = None, None, "", 0.
        node.display, node.gripper_status = Mock(), Mock()
        node._show.side_effect = lambda label: self.hardware.Hardware._show(node, label)
        node.payload = (1.712, 0., 2.6, 115.9)
        scene = Path(__file__).resolve().parents[3] / "sim/robots/dobot_nova5/scene.xml"
        node.model = ArmModel(scene)
        start = tuple(map(math.radians, [23.251, -64.9196, 75.5651, -2.6245, -8.0784, 186.609]))
        self.frame.position, self.frame.mode = start, 5
        link = Mock()
        link.feedback.return_value = Grip(0x8015, 0, 0, 0, 500, 0, 0)
        link.limits.return_value = (0, 12000)
        now = 1.
        node.gripper = LinkedGripper(GripperSession(node.pad.settings, "mock", "min",
            channel=lambda port: link, clock=lambda: now))
        node.gripper._poll()
        self.channel.move.side_effect = lambda q: setattr(self.frame, "position", q)
        self.channel.moving = False

        def tick(*keys, rt=0., count=1):
            """Advance fresh 50 Hz input and serial polling on one simulated clock."""
            nonlocal now
            for _ in range(count):
                now += .02
                self.input_tick(now, *keys, axes=(*ZERO[:5], rt))
                node.gripper._poll()

        with TemporaryDirectory() as folder:
            node.recorder = Recorder(node.model.limits, Mock(), folder)
            tick(count=5)
            tick(MENU, count=6)
            tick(MENU, VIEW, count=2)
            tick(MENU)
            self.assertIsNotNone(node.recorder.data)
            tick(count=3)
            tick(LB, rt=1., count=10)
            link.move.assert_called_once_with(12000, 10)
            link.feedback.return_value = replace(link.feedback.return_value, status=0x803c, position=6667)
            tick(LB, rt=1., count=5)
            link.feedback.return_value = replace(link.feedback.return_value, status=0x8015)
            for i in range(1, 11):
                self.frame.position = (start[0]+.003*i, *start[1:])
                tick()
            tick(VIEW)
            for _ in range(200):
                if not node.recorder.saving:
                    break
                time.sleep(.005)
            self.assertIsNotNone(node.recorder.latest)
            tick(count=5)
            tick(RB)
            tick(RB, VIEW)
            self.assertIsNotNone(node.recorder.play)
            tick(RB, count=6)
            self.channel.move.assert_not_called()
            self.assertEqual(link.move.call_args.args, (500, 10))
            for _ in range(150):
                link.feedback.return_value = replace(link.feedback.return_value,
                                                      position=link.move.call_args.args[0])
                tick(RB)
                if not node.recorder.play:
                    break
            self.assertIsNone(node.recorder.play)
            self.assertEqual(node.label, "REPLAY COMPLETE")
            self.assertEqual([m.args[0] for m in link.move.call_args_list], [12000, 500, 6667])
            self.assertAlmostEqual(self.frame.position[0], start[0]+.03, places=2)
            self.channel.disable.assert_not_called()

    def test_play_gesture_and_abort(self):
        """Drive the real input and stop path with no real command or serial socket."""
        from tempfile import TemporaryDirectory
        from dobot_nova5_moveit.teleoperation.recording import Recorder, Take

        node = self.node
        node.gripper, node.grip_sample = Mock(), None
        node.since = None
        node.payload = (1., 0., 0., 100.)
        self.frame.mode = 5
        report = dict(control=True, state="ready", fault="", feedback=dict(speed=0, position=100),
                      direction="min", limits=(0, 12000), target=None, speed=10, torque=25)
        node.gripper.status.return_value = report
        with TemporaryDirectory() as folder:
            node.recorder = Recorder(LIMITS, Mock(), folder)
            node.recorder.latest = Take(dict(samples=[(0., joints(.1), 100, None, False), (.05, ZERO, 100, None, False)]), LIMITS)
            self.input_tick(1.)
            self.input_tick(1.02, RB)
            self.input_tick(1.04, RB, VIEW)
            self.input_tick(1.06, RB, A, axes=(.8, -.7, 0., 0., 0., 0.))
            self.assertIsNotNone(node.recorder.play)
            self.assertTrue(self.channel.move.called)
            self.assertFalse(node.pad.enabled)
            first_play = node.recorder.play
            self.input_tick(1.08)
            self.assertIsNone(node.recorder.play)
            self.channel.stop.assert_called_once_with()
            node.gripper.inhibit.assert_called()
            self.input_tick(1.10, RB)
            self.assertIsNone(node.recorder.play)
            self.input_tick(1.14)
            self.input_tick(1.16)
            self.input_tick(1.18, RB)
            self.input_tick(1.20, RB, VIEW)
            self.assertIsNotNone(node.recorder.play)
            self.assertIsNot(node.recorder.play, first_play)
            self.assertEqual(node.recorder.play.index, 0)
            self.input_tick(1.23, RB)
            self.assertEqual(node.recorder.play.phase, "RETURN START")
            self.input_tick(1.25, RB, axes=(*ZERO[:5], .8))
            self.assertIsNone(node.recorder.play)
            node._motion.assert_not_called()

    def test_reference_requires_idle(self):
        """Reject a chord entered while braking or moving without replaying it."""
        self.input_tick(1.)
        self.input_tick(1.02, MENU, Y)
        self.frame.mode = 5
        self.input_tick(1.08, MENU, Y)
        self.assertEqual(self.node.pad.reference, "BASE")
        self.input_tick(1.10)
        self.frame.velocity = joints(.02)
        self.input_tick(1.12, MENU, Y)
        self.frame.velocity = ZERO
        self.input_tick(1.14, MENU, Y)
        self.assertEqual(self.node.pad.reference, "BASE")
        self.input_tick(1.16)
        self.input_tick(1.18, MENU)
        self.input_tick(1.20, MENU, Y)
        self.assertEqual(self.node.pad.reference, "TOOL")
        self.node._motion.assert_not_called()
        self.channel.stop.assert_called_once_with()
        self.channel.disable.assert_not_called()

    def test_center_preserves_held_lb(self):
        """Allow another direction under continuous LB after a slow Stop reply."""
        self.input_tick(1., LB, axes=joints(.7))
        self.node._motion.assert_called_once()
        self.node._motion.reset_mock()
        self.channel.poll_stop.return_value = False
        self.assertEqual(self.input_tick(1.02, LB), "STOPPING")
        for i in range(1, 25):
            self.assertEqual(self.input_tick(1.02+i*.02, LB), "STOPPING")
        self.channel.poll_stop.return_value = True
        self.frame.mode = 5
        self.assertEqual(self.input_tick(1.52, LB), "STOPPING")
        self.assertEqual(self.input_tick(1.53, LB, age=.015), "STOPPING")
        self.assertEqual(self.input_tick(1.54, LB), "ENABLED")
        self.node._motion.assert_not_called()
        self.input_tick(1.56, LB, axes=joints(-.7))
        self.node._motion.assert_called_once()
        self.assertGreater(self.node._motion.call_args.args[2][0], 0.)
        self.channel.stop.assert_called_once_with()
        self.channel.disable.assert_not_called()
        self.node._send_twist.assert_called_once_with()

    def start_continuous(self):
        """Select continuous ServoP for an already acknowledged, active motion stream."""
        self.node.continuous_servop = True
        self.node.previous_pose = (90., 32., 150., 0., 0., 45.)
        self.channel.stop_pending = False
        self.assertEqual(self.input_tick(1., LB), "HOLD POSE")
        self.assertEqual(self.node._motion.call_args.args[2], ZERO)
        self.assertTrue(self.node.pad.enabled)
        self.channel.stop.assert_not_called()

    def test_continuous_direction_changes(self):
        """Alternate translation and rotation without blocking the next direction."""
        self.start_continuous()
        for i in range(1, 32):
            self.assertEqual(self.input_tick(1.+i*.02, LB), "HOLD POSE")
        self.input_tick(1.64, LB, axes=joints(-.8))
        self.assertGreater(self.node._motion.call_args.args[2][0], 0.)
        self.assertEqual(self.input_tick(1.66, LB), "HOLD POSE")
        self.input_tick(1.68, LB, 11)
        self.assertGreater(self.node._motion.call_args.args[2][4], 0.)
        self.channel.stop.assert_not_called()
        self.input_tick(1.70, LB)
        self.input_tick(1.72)
        self.assertIsNone(self.node.previous_pose)
        self.assertIsNone(self.node.since)
        self.channel.stop.assert_called_once_with()
        self.channel.disable.assert_not_called()

    def test_continuous_no_initial_target(self):
        """Never create a hold point by pressing LB alone before moving."""
        self.node.continuous_servop = True
        self.node.since = None
        self.channel.moving = False
        self.frame.mode = 5
        self.input_tick(1., LB)
        self.node._motion.assert_not_called()
        self.channel.stop.assert_not_called()

    def test_continuous_disable(self):
        """Let B end a centered stream with one stop and one disable."""
        self.start_continuous()
        self.input_tick(1.02, LB, B)
        self.channel.stop.assert_called_once_with()
        self.channel.disable.assert_called_once_with()
        self.assertIsNone(self.node.previous_pose)
        self.assertIsNone(self.node.dashboard)

    def test_continuous_pad_loss(self):
        """On input timeout stop holding and reject stale LB after reconnection."""
        self.start_continuous()
        self.assertEqual(self.tick(1.11, hand=False), "NO GAMEPAD")
        self.channel.stop.assert_called_once_with()
        self.assertIsNone(self.node.previous_pose)
        self.input_tick(1.13, LB)
        self.frame.mode = 5
        self.assertEqual(self.input_tick(1.19, LB), "RELEASE LB")
        self.input_tick(1.21, LB, 13)
        self.node._motion.assert_called_once()

    def test_continuous_alarm(self):
        """Retain the control interlock and release path when a hold encounters an alarm."""
        self.start_continuous()
        self.frame.error = True
        with self.assertRaisesRegex(Interlock, "ROBOT ALARM"):
            self.input_tick(1.02, LB)
        self.node._release()
        self.channel.stop.assert_called_once_with()
        self.channel.disable.assert_called_once_with()
        self.node._motion.assert_called_once()

    def test_management_beyond_joint_limit(self):
        """Allow both management chords with an out-of-range encoder reading."""
        node = self.node
        node.since = None
        self.channel.owned = self.channel.moving = False
        self.frame.mode, self.frame.enabled = 4, False
        self.frame.position = joints(6.281)
        for start, key in ((1., X), (2., A)):
            self.input_tick(start)
            for i in range(1, 27):
                self.input_tick(start+i*.02, MENU, key)
        self.channel.request_control.assert_called_once_with()
        self.channel.enable.assert_called_once_with()
        node._motion.assert_not_called()

    def test_continuous_joint_limit(self):
        """Stop a held goal that would drive farther beyond a measured limit."""
        self.start_continuous()
        self.frame.position = joints(6.281)
        self.node._motion.side_effect = lambda now, frame, values: check_positions(
            joints(6.282), LIMITS, measured=frame.position)
        self.assertEqual(self.input_tick(1.02, LB), "J1 LIMIT")
        self.assertIsNone(self.node.previous_pose)
        self.channel.stop.assert_called_once_with()
        self.channel.disable.assert_not_called()

    def test_no_delayed_motion_from_braking(self):
        """Discard direction samples released before the next fresh input."""
        self.input_tick(1., LB)
        self.input_tick(1.02, LB, 11)
        self.frame.mode = 5
        self.assertEqual(self.input_tick(1.03, LB, 11), "STOPPING")
        self.input_tick(1.04, LB)
        self.node._motion.assert_not_called()
        self.input_tick(1.06, LB, 11)
        self.node._motion.assert_called_once()

    def test_repress_with_stick_during_stop(self):
        """Track LB during Stop and start on the first fresh sample without a dwell."""
        self.channel.poll_stop.return_value = False
        self.input_tick(1., axes=joints(.5))
        self.frame.mode = 5
        self.input_tick(1.01, LB, axes=joints(.5))
        self.node._motion.assert_not_called()
        self.channel.poll_stop.return_value = True
        self.input_tick(1.02, LB, axes=joints(.5))
        self.assertIsNone(self.node.stop_check)
        self.input_tick(1.03, LB, axes=joints(-.5))
        self.node._motion.assert_called_once()
        self.assertGreater(self.node._motion.call_args.args[2][0], 0.)
        self.channel.stop.assert_called_once_with()

    def test_input_gap_during_centered_stop(self):
        """Require a fresh LB press after losing the pad while braking."""
        self.input_tick(1., LB)
        self.input_tick(1.02, LB)
        self.frame.mode = 5
        self.assertEqual(self.input_tick(1.20, LB), "RELEASE LB")
        self.input_tick(1.22, LB, 13)
        self.node._motion.assert_not_called()

    def test_no_window(self):
        """Continue a valid held input with no viewer or focus publisher."""
        self.tick(1., hold=True)
        self.node._motion.assert_called_once()
        self.channel.stop.assert_not_called()
        self.channel.disable.assert_not_called()

    def test_measured_limit(self):
        """Keep the stop monitor running even when the encoder remains beyond the model."""
        self.frame.position = joints(6.281)
        self.check_pause(hand=False)

    def test_predicted_limit(self):
        """Stop rather than dispatch the first predicted out-of-range step."""
        self.node._motion.side_effect = MotionStop("J2 LIMIT")
        self.assertEqual(self.tick(1., hold=True), "J2 LIMIT")
        self.channel.stop.assert_called_once_with()
        self.channel.disable.assert_not_called()
        self.channel.move_pose.assert_not_called()

    def test_servop_dispatch_timing(self):
        """Accept delayed replies and discard stale computations without revoking LB."""
        self.node.sample = (1, 1., self.frame)
        self.node.last_input = 1.
        self.node.checked = Mock()
        self.node.checked_pose = Mock()
        self.frame.received_ns = 1000000000
        self.frame.device_ms = 1000
        with patch.object(self.hardware.time, "monotonic", return_value=1.015):
            self.node._dispatch(1., self.frame, ZERO, ZERO, ZERO)
        self.channel.move_pose.assert_called_once_with(ZERO)
        self.channel.poll_pose.side_effect = [False, True]
        self.node.checked.assert_not_called()
        for now in (1.020, 1.079):
            with patch.object(self.hardware.time, "monotonic", return_value=now):
                self.hardware.Hardware._motion(self.node, now, self.frame, ZERO)
        self.node.checked.publish.assert_called_once()
        self.assertEqual(self.node.previous_time, 1.079)
        self.node._motion.side_effect = lambda now, frame, values: self.node._dispatch(
            now - SERVO_P_PERIOD - .001, frame, ZERO, ZERO, ZERO)
        self.node.pad.receive(joints(.7), [int(i == LB) for i in range(15)], 1.07)
        self.tick(1.14, hold=True)
        self.assertTrue(self.node.pad.enabled)
        self.assertEqual(self.node.last_candidate_time, 1.079)
        self.channel.move_pose.assert_called_once_with(ZERO)
        self.channel.stop.assert_not_called()
        self.channel.disable.assert_not_called()
        self.node._motion.side_effect = lambda *args: self.hardware.Hardware._motion(self.node, *args)
        self.assertEqual(self.tick(1.181, hold=True), "SERVO TIMEOUT")
        self.channel.stop.assert_called_once_with()
        self.channel.disable.assert_not_called()

    def test_unanswered_pose(self):
        """Stop once on a lost response and never publish an unconfirmed point."""
        self.node.pending_point = (1., self.frame, ZERO, ZERO, ZERO)
        self.node.last_candidate_time = 1.
        self.node._motion.side_effect = lambda *args: self.hardware.Hardware._motion(self.node, *args)
        self.node.pad.receive(joints(.7), [int(i == LB) for i in range(15)], 1.06)
        self.assertEqual(self.tick(1.101, hold=True), "SERVO TIMEOUT")
        self.assertIsNone(self.node.pending_point)
        self.channel.stop.assert_called_once_with()
        self.channel.disable.assert_not_called()
        self.channel.move_pose.assert_not_called()

    def test_limit_during_processing(self):
        """Reject a formerly inward estimate when newer feedback makes it outward."""
        latest = SimpleNamespace(**vars(self.frame))
        self.frame.position = joints(-6.283)
        latest.position = joints(-6.281)
        self.node.sample = (1, 1., latest)
        with patch.object(self.hardware.time, "monotonic", return_value=1.), \
                self.assertRaisesRegex(MotionStop, "J1 LIMIT"):
            self.node._dispatch(1., self.frame, joints(-6.282), ZERO, ZERO)
        self.channel.move_pose.assert_not_called()

    def test_alarm_during_pause(self):
        """A controller alarm must still reach the fault path while input is absent."""
        self.tick(1., hand=False)
        self.frame.error = True
        with self.assertRaisesRegex(Interlock, "ROBOT ALARM"):
            self.tick(1.02, hand=False)
        self.node._release()
        self.channel.stop.assert_called_once_with()
        self.channel.disable.assert_called_once_with()

    def test_stop_timeout_during_pause(self):
        """Escalate a failed stop even with the gamepad offline."""
        self.tick(1., hand=False)
        self.frame.velocity = joints(.01)
        self.assertEqual(self.tick(1.441, hand=False), "STOPPING")
        with self.assertRaisesRegex(Interlock, "STOP MOTION"):
            self.tick(1.81, hand=False)


class GuardTest(unittest.TestCase):
    """Keep single point and tracking checks independent of the network transport."""

    def test_pre_teach_target_rejected(self):
        """Report both angles and the startup step limit for a stale first point."""
        with self.assertRaisesRegex(MotionStop, "^J1 STEP$") as fault:
            check_step(joints(math.radians(23.251)), joints(math.radians(-.6038)), LIMITS,
                       period=SERVO_P_PERIOD)
        for field in ("measured_deg=23.25100", "target_deg=-0.60380", "delta_deg=-23.85480",
                      "limit_deg=0.37500", "first_point=True"):
            self.assertIn(field, fault.exception.detail)

    def test_hardware_presets(self):
        """Start at half the tool speed range without changing per-preset joint caps."""
        self.assertEqual(START_PERCENT, 50)
        self.assertAlmostEqual(MAX_LINEAR * START_PERCENT / 100, .400)
        self.assertAlmostEqual(math.degrees(MAX_ANGULAR * START_PERCENT / 100), 120.)
        self.assertAlmostEqual(MAX_LINEAR, .80)
        self.assertAlmostEqual(math.degrees(MAX_ANGULAR), 240.)
        for percent, degrees in ((10, 5), (20, 5), (50, 12.5), (100, 25)):
            limit = joint_limit(percent)
            self.assertAlmostEqual(math.degrees(limit), degrees)
            check_step(ZERO, joints(limit*.025), LIMITS, ZERO, percent=percent)
            with self.assertRaisesRegex(Interlock, "J1 STEP"):
                check_step(ZERO, joints(limit*.026), LIMITS, ZERO, percent=percent)
            with self.assertRaisesRegex(Interlock, "J1 SPEED"):
                check_step(ZERO, joints(limit*.022), LIMITS, ZERO, .010, percent=percent)
        for bad in (0, 101, math.nan):
            with self.assertRaisesRegex(Interlock, "INVALID SPEED"):
                check_step(ZERO, ZERO, LIMITS, percent=bad)

    def test_trajectory(self):
        """Accept an exact permutation and reject duplicate names or multi-point paths."""
        self.assertEqual(target_positions(JOINTS[::-1], [point()]), tuple(reversed(range(6))))
        for names, points in ((JOINTS, []), (JOINTS, [point()] * 2), ([JOINTS[0]] * 6, [point()])):
            with self.assertRaises(Interlock):
                target_positions(names, points)

    def test_invalid_fields(self):
        """Reject non-position paths, invalid durations and invalid floating point values."""
        for p in (point(positions=ZERO[:5]), point(positions=joints(math.nan)),
                  point(velocities=ZERO), point(accelerations=ZERO), point(effort=ZERO),
                  point(time_from_start=SimpleNamespace(sec=1, nanosec=0))):
            with self.assertRaises(Interlock):
                target_positions(JOINTS, [p])

    def test_backend_period(self):
        """Reject cross-backend samples and keep the speed bound per second."""
        pose = point(time_from_start=SimpleNamespace(sec=0, nanosec=30000000))
        self.assertEqual(target_positions(JOINTS, [pose], period=SERVO_P_PERIOD), tuple(range(6)))
        with self.assertRaises(Interlock):
            target_positions(JOINTS, [pose])
        with self.assertRaises(Interlock):
            target_positions(JOINTS, [point()], period=SERVO_P_PERIOD)
        step = joints(math.radians(.375))
        check_step(ZERO, step, LIMITS, period=SERVO_P_PERIOD)
        with self.assertRaisesRegex(Interlock, "STEP"):
            check_step(ZERO, step, LIMITS)

    def test_servo_position_bounds(self):
        """Keep simulation and hardware Servo on the unmodified URDF bounds."""
        config = Path(__file__).resolve().parents[1] / "config/teleoperation/servo.yaml"
        servo = yaml.safe_load(config.read_text(encoding="utf-8"))
        self.assertEqual(servo["joint_limit_margin"], 0.0)

    def test_limit_direction(self):
        """Accept either direction inside the former buffers, without wrapping J1."""
        for sign in (-1., 1.):
            actual = joints(sign * 6.22)
            check_step(actual, joints(sign * 6.219), LIMITS)
            check_step(actual, joints(sign * 6.221), LIMITS)
            for goal, reason in ((6.22-2*math.pi, "STEP"), (6.27, "STEP"), (math.inf, "INVALID")):
                with self.assertRaisesRegex(Interlock, reason):
                    check_step(actual, joints(goal * sign), LIMITS)

    def test_exact_joint_limits(self):
        """Include each endpoint and reject even the next float beyond either bound."""
        for i, bounds in enumerate(LIMITS):
            for limit in bounds:
                with self.subTest(joint=i+1, limit=limit):
                    edge, inside, outside = list(ZERO), list(ZERO), list(ZERO)
                    edge[i] = limit
                    inside[i] = limit - math.copysign(0.001, limit)
                    outside[i] = math.nextafter(limit, math.copysign(math.inf, limit))
                    check_step(inside, edge, LIMITS)
                    check_step(edge, inside, LIMITS)
                    check_step(outside, edge, LIMITS)
                    with self.assertRaisesRegex(MotionStop, f"J{i+1} LIMIT"):
                        check_step(edge, outside, LIMITS)

    def test_hardware_recovery_direction(self):
        """Allow recovery at either end of every axis, including partial inward steps."""
        for i, degrees in enumerate((360, 180, 160, 360, 360, 360)):
            for sign in (-1, 1):
                edge = list(ZERO)
                edge[i] = sign * math.radians(degrees)
                outside, farther = edge.copy(), edge.copy()
                outside[i] += sign * .0001
                farther[i] += sign * .0002
                check_positions(edge, HARDWARE_LIMITS)
                check_positions(outside, HARDWARE_LIMITS, measured=farther)
                check_positions(edge, HARDWARE_LIMITS, measured=outside)
                for q in (edge, outside):
                    with self.assertRaisesRegex(MotionStop, f"J{i+1} LIMIT"):
                        check_positions(farther, HARDWARE_LIMITS, measured=q)

    def test_tracking_and_rate(self):
        """Enforce step size against feedback as well as elapsed time and last command."""
        check_step(ZERO, joints(0.001), LIMITS, ZERO)
        for target, previous, elapsed, reason in (
                (0.006, 0., 0.025, "STEP"), (0.002, 0., 0.005, "SPEED"),
                (0., 0.006, 0.025, "TRACKING"), (0., 0., 0.101, "TIMING"),
                (0., 0., math.nan, "TIMING"), (0., math.inf, 0.025, "TIMING")):
            with self.assertRaisesRegex(Interlock, reason):
                check_step(ZERO, joints(target), LIMITS, joints(previous), elapsed)

    def test_bare_arm(self):
        """Check error flags, speed and FK tolerances independently of MuJoCo installation."""
        model = ArmModel.__new__(ArmModel)
        model.limits = LIMITS
        model.pose = Mock(return_value=((0., 0., 0.), (1., 0., 0., 0.)))
        frame = dict(tcp=(0., 0., 0., 0., 0., 0., -1.), mode=5, error=False, collision=False,
                     paused=False, velocity=ZERO, position=ZERO, unloaded=True)
        model.measure(SimpleNamespace(**frame))
        for change in (dict(tcp=None), dict(error=True), dict(collision=True), dict(paused=True),
                       dict(unloaded=False),
                       dict(velocity=joints(0.4)), dict(tcp=(0.004, 0., 0., 0., 0., 0., 1.)),
                       dict(tcp=(0., 0., 0., 1., 0., 0., 0.))):
            with self.assertRaises(Interlock):
                model.measure(SimpleNamespace(**{**frame, **change}))

    def test_tool_payload_is_telemetry(self):
        """Keep tool feedback out of the motion gate, including single-precision echoes."""
        model = ArmModel.__new__(ArmModel)
        model.limits = LIMITS
        model.pose = Mock(return_value=((0., 0., 0.), (1., 0., 0., 0.)))
        frame = SimpleNamespace(tcp=ZERO, mode=4, enabled=False, error=False, collision=False,
                                paused=False, velocity=ZERO, position=ZERO, unloaded=True,
                                payload=(0.,)*4, expected_payload=(1.712, 0., 2.6, 115.9))
        model.measure(frame, compare_tcp=False)
        frame.mode, frame.enabled = 5, True
        model.measure(frame, compare_tcp=False)
        frame.payload = (1.7120000123977661, 0., 2.5999999046325684, 115.9000015258789)
        frame.unloaded = False
        model.measure(frame, compare_tcp=False)
        frame.mode = 7
        frame.payload = (1.712, 0., -2.6, 115.9)
        model.measure(frame, compare_tcp=False)

    def test_servop_measurement(self):
        """Keep measured limits and alarm checks independent of absolute FK bias."""
        model = ArmModel.__new__(ArmModel)
        model.limits = LIMITS
        model.pose = Mock(return_value=((.01, .02, .03), (1., 0., 0., 0.)))
        frame = SimpleNamespace(tcp=(0., 0., 0., 1., 0., 0., 0.), mode=5, error=False, collision=False,
                                paused=False, velocity=ZERO, position=ZERO, unloaded=True)
        model.measure(frame, compare_tcp=False)
        with self.assertRaisesRegex(Interlock, "FK MISMATCH"):
            model.measure(frame)
        frame.velocity = joints(math.radians(24.))
        model.measure(frame, percent=10, compare_tcp=False)
        with self.assertRaisesRegex(Interlock, "OVERSPEED"):
            model.measure(frame, percent=10)
        frame.velocity = ZERO
        frame.position = joints(6.281)
        model.measure(frame, compare_tcp=False)
        model.measure(frame, stopping=True, compare_tcp=False)
        frame.position = joints(math.nan)
        with self.assertRaisesRegex(Interlock, "INVALID JOINTS"):
            model.measure(frame, compare_tcp=False)
        frame.error = True
        with self.assertRaisesRegex(Interlock, "ROBOT ALARM"):
            model.measure(frame, stopping=True, compare_tcp=False)

    def test_stop_feedback_flags(self):
        """Accept a paused queue only for observation, retaining every other check."""
        model = ArmModel.__new__(ArmModel)
        model.limits = LIMITS
        model.pose = Mock(return_value=((0., 0., 0.), (1., 0., 0., 0.)))
        fields = dict(tcp=(0., 0., 0., 0., 0., 0., 1.), mode=7, error=False, collision=False,
                      paused=True, velocity=ZERO, position=ZERO, unloaded=True)
        for change in ({}, dict(mode=10, paused=False)):
            frame = SimpleNamespace(**{**fields, **change})
            with self.assertRaisesRegex(Interlock, "QUEUE PAUSED"):
                model.measure(frame)
            model.measure(frame, stopping=True)
        for change, reason in ((dict(error=True), "ROBOT ALARM"), (dict(mode=9), "ROBOT ALARM"),
                               (dict(collision=True), "ROBOT COLLISION"), (dict(mode=11), "ROBOT COLLISION"),
                               (dict(tcp=None), "CHECK FRAME"), (dict(unloaded=False), "CHECK PAYLOAD")):
            with self.assertRaisesRegex(Interlock, reason):
                model.measure(SimpleNamespace(**{**fields, **change}), stopping=True)


class TeachExitTest(unittest.TestCase):
    """Verify the isolated post-backdrive disable gesture without commanding a robot."""

    def setUp(self):
        """Begin with a healthy idle frame and no prior button samples."""
        self.gate = TeachExit(.1)
        self.frame = SimpleNamespace(mode=5, enabled=True, paused=False, error=False,
                                     collision=False, unloaded=True, tcp=ZERO, velocity=ZERO)

    def send(self, stamp, *pressed):
        """Deliver a centered SDL sample."""
        self.gate.receive(ZERO, [int(i in pressed) for i in range(15)], stamp, True)

    def test_fresh_b_only(self):
        """Reject a held B, menu shortcuts and motion until a fresh single press."""
        self.frame.mode = 6
        self.assertEqual(self.gate.update(self.frame, 0., 0.), "BACKDRIVE")
        self.send(.1, B)
        self.frame.mode = 5
        self.assertEqual(self.gate.update(self.frame, .2, .2), "WAIT STILL")
        self.assertEqual(self.gate.update(self.frame, .71, .71), "B TO DISABLE")
        self.send(.72, B)
        for i, key in enumerate((MENU, LB)):
            self.send(.73+i*.02)
            self.send(.74+i*.02, B, key)
        self.assertEqual(self.gate.update(self.frame, .77, .77), "B TO DISABLE")
        self.send(.78)
        self.send(.79, B)
        self.assertEqual(self.gate.update(self.frame, .80, .80), "DISABLE REQUEST")
        self.assertEqual(self.gate.update(self.frame, .81, .81), "B TO DISABLE")

    def test_interrupted_idle(self):
        """Cancel pending input on movement or abnormal feedback."""
        for change in (dict(error=True), dict(collision=True), dict(paused=True), dict(tcp=None),
                       dict(velocity=joints(.01)), dict(mode=7), dict(unloaded=False)):
            self.gate.update(self.frame, .0, .0)
            self.gate.update(self.frame, .51, .51)
            self.send(.52)
            self.send(.53, B)
            bad = SimpleNamespace(**{**vars(self.frame), **change})
            expected = "QUEUE PAUSED" if bad.paused else "CHECK ROBOT"
            self.assertEqual(self.gate.update(bad, .54, .54), expected)
            self.assertEqual(self.gate.update(self.frame, .55, .55), "WAIT STILL")
            self.gate.reset()

    def test_feedback_gap_during_backdrive(self):
        """Preserve the interruption and discard all input until a fresh release."""
        self.frame.mode = 6
        self.gate.feedback_gap()
        self.send(.10, B)
        self.assertEqual(self.gate.update(self.frame, .25, .25), "BACKDRIVE")
        self.frame.mode = 5
        self.assertEqual(self.gate.update(self.frame, .31, .31), "WAIT STILL")
        self.send(.55)
        self.send(.80, B)
        self.assertEqual(self.gate.update(self.frame, .82, .82), "B TO DISABLE")
        self.send(.83, B)
        self.assertEqual(self.gate.update(self.frame, .84, .84), "B TO DISABLE")
        self.send(.85)
        self.send(.86, B)
        self.assertEqual(self.gate.update(self.frame, .87, .87), "DISABLE REQUEST")
        self.assertTrue(self.gate.interrupted)

    def test_gap_drops_pending_b(self):
        """Repeat the quiet interval even when the previous B press was already valid."""
        self.gate.update(self.frame, .0, .0)
        self.gate.update(self.frame, .51, .51)
        self.send(.52)
        self.send(.53, B)
        self.gate.feedback_gap()
        self.assertEqual(self.gate.update(self.frame, .60, .60), "WAIT STILL")
        self.assertEqual(self.gate.update(self.frame, 1.09, 1.09), "WAIT STILL")
        self.assertEqual(self.gate.update(self.frame, 1.11, 1.11), "B TO DISABLE")
        self.send(1.12)
        self.send(1.13, B)
        self.send(1.14, B, MENU)
        self.assertEqual(self.gate.update(self.frame, 1.15, 1.15), "B TO DISABLE")


class StopCheckTest(unittest.TestCase):
    """Reject incomplete stops independently of the network transport."""

    def setUp(self):
        """Begin at a known monotonic instant in enabled idle mode."""
        self.stop = StopCheck(0.)
        self.frame = SimpleNamespace(mode=5, velocity=ZERO, paused=False)

    def test_paused_queue(self):
        """Inhibit motion until a post-stop pause clears and fail on persistent pause."""
        self.frame.paused = True
        self.stop.complete(.008, .008, self.frame, False)
        self.assertFalse(self.stop.complete(.590, .590, self.frame, True))
        self.frame.paused = False
        self.assertTrue(self.stop.complete(.600, .600, self.frame, True))
        for mode in (5, 10):
            self.frame.mode, self.frame.paused = mode, mode == 5
            with self.assertRaisesRegex(Interlock, "QUEUE PAUSED"):
                self.stop.complete(1., 1., self.frame, True)

    def test_delayed_reply(self):
        """Wait through a 557 ms reply delay only while feedback remains quiet."""
        for i in range(1, 70):
            now = i * .008
            self.assertFalse(self.stop.complete(now, now, self.frame, False))
        self.assertTrue(self.stop.complete(.557, .552, self.frame, True))

    def test_early_reply(self):
        """Require post-request feedback, advancing samples and controller idle."""
        self.assertFalse(self.stop.complete(.001, -.001, self.frame, True))
        self.assertFalse(self.stop.complete(.008, .008, self.frame, True))
        self.assertFalse(self.stop.complete(.059, .008, self.frame, True))
        self.frame.mode = 7
        self.assertFalse(self.stop.complete(.064, .064, self.frame, True))
        self.frame.mode = 5
        self.assertTrue(self.stop.complete(.072, .072, self.frame, True))

    def test_movement_deadline(self):
        """Trip at 800 ms despite a successful Stop reply if motion continues."""
        self.frame.velocity = joints(math.radians(.2))
        self.assertFalse(self.stop.complete(.799, .799, self.frame, True))
        with self.assertRaisesRegex(Interlock, "STOP MOTION"):
            self.stop.complete(.800, .800, self.frame, True)

    def test_delayed_settling(self):
        """Allow a stop to settle after the former deadline without delaying success."""
        self.frame.velocity = joints(.01)
        self.assertFalse(self.stop.complete(.441, .441, self.frame, False))
        self.frame.velocity = ZERO
        self.frame.mode = 5
        self.assertFalse(self.stop.complete(.520, .520, self.frame, False))
        self.assertTrue(self.stop.complete(.591, .591, self.frame, True))

    def test_movement_after_quiet(self):
        """Keep checking the encoders during the entire wait for a reply."""
        self.stop.complete(.030, .030, self.frame, False)
        self.stop.complete(.090, .090, self.frame, False)
        self.frame.velocity = joints(-.003)
        with self.assertRaisesRegex(Interlock, "STOP MOTION"):
            self.stop.complete(.850, .850, self.frame, False)

    def test_missing_reply_or_idle(self):
        """Distinguish silence from a controller that remains in running mode."""
        self.frame.mode = 7
        self.stop.complete(.008, .008, self.frame, False)
        with self.assertRaisesRegex(Interlock, "STOP TIMEOUT"):
            self.stop.complete(1., 1., self.frame, False)
        with self.assertRaisesRegex(Interlock, "STOP NOT IDLE"):
            self.stop.complete(1., 1., self.frame, True)


@unittest.skipUnless(find_spec("mujoco"), "Requires the teleoperation MuJoCo environment.")
class CartesianTest(unittest.TestCase):
    """Verify the actual Cartesian wire target independently of a running controller."""

    def setUp(self):
        """Set a measured TCP whose horizontal axes differ from the base axes."""
        from dobot_nova5_moveit.teleoperation import cartesian

        self.cart = cartesian
        self.frame = self.feedback((0., 0., 90.2))

    def feedback(self, angles):
        """Create a Tool 0 sample and derive its ROS orientation from the measured angles."""
        w, x, y, z = self.cart.quaternion(angles)
        return SimpleNamespace(tcp=(.121, -.25, .47, x, y, z, w), rpy_deg=angles)

    def test_tool_increment(self):
        """Preserve frame bias and compose a body-frame translation and roll."""
        pose = self.cart.servo_pose(self.frame, ZERO, None, .2)
        self.assertEqual(pose, (121., -250., 470., 0., 0., 90.2))
        twist = (.005, 0., 0., math.radians(2), 0., 0.)
        actual = self.cart.servo_pose(self.frame, twist, pose, .2)
        self.assertAlmostEqual(actual[0], 121 + .15 * math.cos(math.radians(90.2)), places=6)
        self.assertAlmostEqual(actual[1], -250 + .15 * math.sin(math.radians(90.2)), places=6)
        self.assertEqual(actual[2:], (470., .06, 0., 90.2))

    def test_reference_axes_at_tcp(self):
        """Check both translation and rotation at a tilted, off-origin flange."""
        import numpy as np

        scene = Path(__file__).resolve().parents[3] / "sim/robots/dobot_nova5/scene.xml"
        arm = ArmModel(scene)
        stream = self.cart.ToolStream(arm)
        angles = tuple(np.radians([23., -35., 95., -35., 60., 15.]))
        xyz, quat = arm.pose(angles)
        rotation = self.cart._rotation(quat)
        frame = SimpleNamespace(tcp=(*xyz, *quat[1:], quat[0]), rpy_deg=self.cart.rpy(rotation),
                                position=angles, velocity=ZERO, mode=5, collision=False, error=False,
                                paused=False, unloaded=True)
        for axis in range(3):
            unit = np.eye(3)[axis]
            delta = self.cart._rotation(self.cart.quaternion(unit * SERVO_P_PERIOD))
            for name, basis in (("BASE", np.eye(3)), ("TOOL", rotation)):
                for translate in (True, False):
                    twist = np.r_[unit*.001, ZERO[:3]] if translate else np.r_[ZERO[:3], np.radians(unit)]
                    pose, _, bounded = stream.step(frame, twist, None, 50, .5, reference=name)
                    np.testing.assert_allclose(bounded, twist)
                    expected_xyz = xyz + basis @ unit * .001 * SERVO_P_PERIOD if translate else xyz
                    np.testing.assert_allclose(pose[:3], np.multiply(expected_xyz, 1000), atol=1e-6, rtol=0.)
                    expected = rotation if translate else (delta @ rotation if name == "BASE" else rotation @ delta)
                    actual = self.cart._rotation(self.cart.quaternion(pose[3:]))
                    np.testing.assert_allclose(actual, expected, atol=3e-8, rtol=0.)
        with self.assertRaisesRegex(Interlock, "CHECK FRAME"):
            stream.step(frame, ZERO, None, 50, .5, reference="unknown")

    def test_j3_near_hardware_boundary(self):
        """Validate the observed Nova 5 pose and both Cartesian directions at J3."""
        import numpy as np

        scene = Path(__file__).resolve().parents[3] / "sim/robots/dobot_nova5/scene.xml"
        arm = ArmModel(scene)
        stream = self.cart.ToolStream(arm)
        q = np.radians([-302.58444, -93.47906, 159.86076, -114.65164, 55.6087, 219.16838])
        np.testing.assert_allclose(np.degrees(arm.limits[:, 1]), [360, 180, 160, 360, 360, 360])
        check_positions(q, arm.limits)
        for angle in (159.86076, 160., 160.001):
            q[2] = math.radians(angle)
            xyz, quat = arm.pose(q)
            frame = SimpleNamespace(tcp=(*xyz, *quat[1:], quat[0]), rpy_deg=self.cart.rpy(self.cart._rotation(quat)),
                                    position=q, velocity=ZERO, mode=5, collision=False, error=False,
                                    paused=False, unloaded=True)
            arm.measure(frame, compare_tcp=False)
            jac = np.empty((6, 6))
            arm.mj.mj_jacBody(arm.model, arm.data, jac[:3], jac[3:], arm.flange.id)
            twist = jac[:, 2] * .05
            _, predicted, _ = stream.step(frame, -twist, None, 50, .5, reference="BASE")
            self.assertLess(predicted[2], q[2])
            if angle >= 160.:
                with self.assertRaisesRegex(MotionStop, "J3 LIMIT"):
                    stream.step(frame, twist, None, 50, .5, reference="BASE")

    def test_fixed_target_with_feedback_jitter(self):
        """Check a fixed wire pose and a fresh residual estimate without encoder drift."""
        import numpy as np

        scene = Path(__file__).resolve().parents[3] / "sim/robots/dobot_nova5/scene.xml"
        arm = ArmModel(scene)
        stream = self.cart.ToolStream(arm)
        angles = tuple(np.radians([23., -35., 95., -35., 60., 15.]))
        xyz, quat = arm.pose(angles)
        frame = SimpleNamespace(tcp=(*xyz, *quat[1:], quat[0]), rpy_deg=self.cart.rpy(self.cart._rotation(quat)),
                                position=angles, velocity=ZERO, mode=5, collision=False, error=False,
                                paused=False, unloaded=True)
        motion = (.001, -.001, .002, .002, -.001, .001)
        target, estimate, _ = stream.step(frame, motion, None, 50, .5)
        for jitter in (0., 1e-6, -1e-6, 2e-6):
            frame.tcp = (xyz[0]+jitter, *frame.tcp[1:])
            pose, predicted, bounded = stream.step(frame, ZERO, target, 50, .5, hold=True)
            self.assertEqual(pose, target)
            self.assertEqual(bounded, ZERO)
            if not jitter:
                np.testing.assert_allclose(estimate, predicted, atol=1e-8)
            else:
                self.assertNotEqual(estimate, predicted)
        for twist, previous in ((motion, target), (ZERO, None)):
            with self.assertRaisesRegex(Interlock, "INVALID HOLD"):
                stream.step(frame, twist, previous, 50, .5, hold=True)
        frame.tcp = (xyz[0]+.01, *frame.tcp[1:])
        held, predicted, _ = stream.step(frame, ZERO, target, 50, .5, hold=True)
        self.assertEqual(held, target)
        self.assertGreater(max(abs(a - b) for a, b in zip(predicted, angles)), math.radians(.375))
        check_positions(predicted, arm.limits)
        with patch.object(np.linalg, "lstsq", return_value=(np.full(6, math.nan),)):
            with self.assertRaisesRegex(MotionStop, "NO JOINT ESTIMATE"):
                stream.step(frame, ZERO, target, 50, .5, hold=True)

    def test_self_contact_only(self):
        """Ignore floor contacts but still reject simultaneous link contacts."""
        arm = ArmModel(Path(__file__).resolve().parents[3] / "sim/robots/dobot_nova5/scene.xml")
        arm.pose((0., 2.4, 1.2, -2.7, -1.8, 0.))
        floor = arm.model.geom("floor").id
        self.assertTrue(arm.data.ncon)
        self.assertTrue(all(floor in contact.geom for contact in arm.data.contact))
        for angles in ((0., 1.8, -1.5, 2.4, -2.4, 0.), (0., 2.7, 1.2, .9, .3, 0.)):
            with self.assertRaisesRegex(Interlock, "MODEL CONTACT"):
                arm.pose(angles)

    def test_close_links_without_contact(self):
        """Accept sub-centimeter link clearance for both moving and held targets."""
        arm = ArmModel(Path(__file__).resolve().parents[3] / "sim/robots/dobot_nova5/scene.xml")
        angles = (0., 1.8, -1.5, 2.4, -2.08, 0.)
        xyz, quat = arm.pose(angles)
        gap = arm.mj.mj_geomDistance(arm.model, arm.data, arm.model.geom("Link3_collision").id,
                                     arm.model.geom("Link6_collision").id, .02, None)
        self.assertTrue(0. < gap < .01)
        frame = SimpleNamespace(tcp=(*xyz, *quat[1:], quat[0]), rpy_deg=self.cart.rpy(self.cart._rotation(quat)),
                                position=angles, velocity=ZERO, mode=5, collision=False, error=False,
                                paused=False, unloaded=True)
        stream = self.cart.ToolStream(arm)
        target, _, _ = stream.step(frame, joints(.001), None, 50, .5)
        held, _, _ = stream.step(frame, ZERO, target, 50, .5, hold=True)
        self.assertEqual(held, target)

    def test_simultaneous_twist(self):
        """Use the measured body rotation for translation and angular velocity."""
        import mujoco as mj
        import numpy as np

        frame = self.feedback((32., -26., 68.))
        twist = (.002, -.003, .005, .01, -.02, .03)
        actual = self.cart.servo_pose(frame, twist, None, .2)
        q = self.cart.quaternion(frame.rpy_deg)
        world = np.empty(3)
        mj.mju_rotVecQuat(world, np.array(twist[:3]), q)
        np.testing.assert_allclose(actual[:3], (np.array(frame.tcp[:3]) + world*.03)*1000, atol=1e-6)
        delta = np.empty(3)
        mj.mju_subQuat(delta, self.cart.quaternion(actual[3:]), q)
        np.testing.assert_allclose(delta/.03, twist[3:], atol=1e-6)

    def test_orientation_convention(self):
        """Match the MuJoCo fixed-axis XYZ convention for mixed and near-boundary poses."""
        import mujoco as mj
        import numpy as np

        for angles in ((32., -26., 68.), (179.99, 88.9, -175.), (-92., 90., 83.)):
            expected = np.empty(4)
            mj.mju_euler2Quat(expected, np.radians(angles), "XYZ")
            np.testing.assert_allclose(self.cart.quaternion(angles), expected, rtol=0., atol=1e-14)

    def test_tool_speed_presets(self):
        """Apply the startup, maximum and minimum scales to a full-period tool step."""
        frame = self.feedback((0., 0., 0.))
        for scale, mm, degrees in ((.5, 12., 3.60), (1., 24., 7.20), (.1, 2.4, .72)):
            twist = (MAX_LINEAR * scale, 0., 0., MAX_ANGULAR * scale, 0., 0.)
            pose = self.cart.servo_pose(frame, twist, None, scale)
            self.assertEqual(pose, (121. + mm, -250., 470., degrees, 0., 0.))

    def test_native_limits_and_previews(self):
        """Screen all tool directions at a pose above the MoveIt approach threshold."""
        import numpy as np

        scene = Path(__file__).resolve().parents[3] / "sim/robots/dobot_nova5/scene.xml"
        arm = ArmModel(scene)
        stream = self.cart.ToolStream(arm)
        angles = tuple(np.radians([23.251, -64.9196, 75.5651, -2.6245, -8.0784, 186.609]))
        xyz, quat = arm.pose(angles)
        self.assertGreater(flange_condition(arm.model, arm.data), 30.)
        frame = SimpleNamespace(tcp=(*xyz, *quat[1:], quat[0]), rpy_deg=self.cart.rpy(self.cart._rotation(quat)),
                                position=angles, velocity=ZERO, mode=4, collision=False, error=False,
                                paused=False, unloaded=True)
        limited = False
        for axis in range(6):
            for sign in (-1, 1):
                twist = np.eye(6)[axis] * sign * (MAX_LINEAR if axis < 3 else MAX_ANGULAR)
                pose, forecast, bounded = stream.step(frame, twist, None, 100, 1.)
                self.assertGreater(sign * bounded[axis], 0.)
                self.assertLessEqual(abs(bounded[axis]), abs(twist[axis]))
                limited |= abs(bounded[axis]) < abs(twist[axis])
                check_step(angles, forecast, arm.limits, period=SERVO_P_PERIOD, percent=100)
                self.assertEqual(pose, self.cart.servo_pose(frame, bounded, None, 1.))
        self.assertTrue(limited)

    def test_reference_and_speed(self):
        """Accept changes in speed and prior target while rejecting invalid wire values."""
        for previous in ((119., -250., 470., 0., 0., 90.2), (121., -250., 470., 0., 0., 90.8)):
            self.assertEqual(self.cart.servo_pose(self.frame, ZERO, previous, .1),
                             self.cart.servo_pose(self.frame, ZERO, None, .1))
        for target in (joints(.01), (0., 0., 0., 0., 0., math.radians(3.))):
            self.assertEqual(self.cart.servo_pose(self.frame, target, None, .1),
                             self.cart.servo_pose(self.frame, target, None, .02))
        with self.assertRaisesRegex(Interlock, "INVALID SPEED"):
            self.cart.servo_pose(self.frame, joints(math.nan), None, .1)
        with self.assertRaisesRegex(Interlock, "CHECK FRAME"):
            self.cart.servo_pose(self.frame, ZERO, joints(math.inf), .1)
        for field in ("tcp", "rpy_deg"):
            frame = self.feedback((0., 0., 0.))
            setattr(frame, field, None)
            with self.assertRaisesRegex(Interlock, "CHECK FRAME"):
                self.cart.servo_pose(frame, ZERO, None, .1)

    def test_wrist_directions(self):
        """Allow finite least-squares estimates even at a rank-deficient wrist."""
        import numpy as np

        scene = Path(__file__).resolve().parents[3] / "sim/robots/dobot_nova5/scene.xml"
        arm = ArmModel(scene)
        stream = self.cart.ToolStream(arm)
        for wrist in (.34, 0.):
            q = np.radians([-.60, -15., 96.90, -50.62, wrist, -.21])
            xyz, quat = arm.pose(q)
            frame = SimpleNamespace(tcp=(*xyz, *quat[1:], quat[0]), rpy_deg=self.cart.rpy(self.cart._rotation(quat)),
                                    position=q, velocity=ZERO, mode=4, collision=False, error=False,
                                    paused=False, unloaded=True)
            for axis in range(6):
                for sign in (-1, 1):
                    twist = np.eye(6)[axis] * sign * (MAX_LINEAR if axis < 3 else MAX_ANGULAR) * .5
                    _, estimate, bounded = stream.step(frame, twist, None, 50, .5)
                    self.assertGreater(sign * bounded[axis], 0.)
                    check_positions(estimate, arm.limits)

    def test_euler_boundaries(self):
        """Follow the short physical rotation across either Euler wrap direction."""
        for sign in (-1, 1):
            frame = self.feedback((0., 0., sign * 179.98))
            target = (0., 0., 0., 0., 0., math.radians(sign * 1.4))
            pose = self.cart.servo_pose(frame, target, None, .2)
            self.assertAlmostEqual(pose[5], sign * 180.022)
            wrapped = self.feedback((0., 0., -sign * 179.978))
            self.assertEqual(self.cart.servo_pose(wrapped, ZERO, pose, .2), pose)
        for pitch in (89., -89.4, 90., -90., 90.1, -91.):
            frame = self.feedback((32., pitch, -17.))
            pose = self.cart.servo_pose(frame, ZERO, None, .2)
            self.assertEqual(pose[3:], frame.rpy_deg)

    def test_pitch_crossing(self):
        """Retain the local XYZ branch through pitch 90 with nonzero yaw."""
        frame = self.feedback((0., 89.99, 22.))
        target = (0., 0., 0., 0., math.radians(1.), 0.)
        pose = self.cart.servo_pose(frame, target, None, .5)
        self.assertEqual(pose[3:], (0., 90.02, 22.))

    def test_logged_orientation(self):
        """Cross the former Rz boundary from the recorded stationary orientation."""
        frame = self.feedback((96.3789, 30.3993, -179.6748))
        target = (0., 0., 0., 0., -math.radians(15.), 0.)
        pose = self.cart.servo_pose(frame, target, None, .5)
        self.assertTrue(-181. < pose[5] < -180.)
        dot = abs(self.cart.quaternion(pose[3:]) @ self.cart.quaternion(frame.rpy_deg))
        self.assertAlmostEqual(math.degrees(2 * math.acos(dot)), .45, places=5)


class SessionProfileTest(unittest.TestCase):
    """Check payload selection without accessing the operator's home directory."""

    def test_missing_profile(self):
        """Keep preview and bare-arm support but never enable a linked arm unconfigured."""
        from tempfile import TemporaryDirectory
        from dobot_nova5_moveit.teleoperation.payload import session_profile

        with TemporaryDirectory() as directory, patch.object(Path, "home", return_value=Path(directory)):
            self.assertEqual(session_profile("", linked=False, live=True), "")
            self.assertEqual(session_profile("", linked=True, live=False), "")
            with self.assertRaisesRegex(ValueError, "Missing calibrated"):
                session_profile("", linked=True, live=True)

    def test_local_profile(self):
        """Select calibrated data by default and still validate overrides and simulation files."""
        from tempfile import TemporaryDirectory
        from dobot_nova5_moveit.teleoperation.payload import load_payload, session_profile

        with TemporaryDirectory() as directory, patch.object(Path, "home", return_value=Path(directory)):
            profile = Path(directory) / ".config/dobot_nova5/ctag2f120d_418_01.yaml"
            profile.parent.mkdir(parents=True)
            profile.write_text("source: commissioned\nmass_kg: 1.2\ncenter_mm: [1, 2, 3]\n")
            for live in (True, False):
                selected = session_profile("", linked=True, live=live)
                self.assertEqual(load_payload(selected, live), (1.2, 1., 2., 3.))
            self.assertEqual(session_profile("other.yaml", linked=True, live=True), "other.yaml")
            self.assertEqual(session_profile("", linked=False, live=True), "")
            profile.write_text(profile.read_text().replace("commissioned", "simulation"))
            with self.assertRaisesRegex(ValueError, "Simulation"):
                load_payload(session_profile("", linked=True, live=True), True)


class AlarmTest(unittest.TestCase):
    """Check the SDK alarm transport and recovery guard without contacting hardware."""

    def setUp(self):
        """Use an isolated channel, a steady clock and synthetic diagnostic records."""
        self.socket = Mock()
        connect = patch("socket.create_connection", return_value=self.socket)
        self.addCleanup(connect.stop)
        self.connect = connect.start()
        self.actions = GamepadActions()
        self.recovery = alarms.AlarmRecovery("localhost", self.actions)
        self.recovery.reader.poll = Mock(return_value=("Alarm", ALARM, True))
        self.frame = SimpleNamespace(mode=9, enabled=True, error=True, inactive=True, paused=False,
                                     unloaded=True, tcp=ZERO, velocity=ZERO, collision=False, safety_stops_released=True)
        self.check = Mock()
        self.now = 1.

    def tick(self, *keys, count=1, available=True, axes=ZERO):
        """Advance both the controller and the Xbox by the same number of frames."""
        buttons = [int(i in keys) for i in range(15)]
        for _ in range(count):
            self.now += .02
            self.actions.receive(axes, buttons, self.now, available)
            with patch.object(alarms.time, "monotonic", return_value=self.now):
                state = self.recovery.update(self.now, self.now, self.frame, self.check)
        return state

    def hold(self):
        """Complete exactly one manual confirmation up to the final alarm lookup."""
        self.assertEqual(self.tick(count=22), "ALARM READY")
        self.assertEqual(self.tick(MENU, L3, count=25), "HOLD MENU+L3")
        self.connect.assert_not_called()
        for _ in range(5):
            if self.tick(MENU, L3) == "ALARM CHECK":
                break
        self.connect.assert_called_once()
        self.socket.sendall.assert_not_called()

    def test_read_only_details(self):
        """Reject incomplete snapshots without changing the controller language."""
        with patch.object(alarms, "HTTPConnection") as http:
            response = http.return_value.getresponse.return_value
            response.status = 200
            response.read.return_value = json.dumps({"errMsg": [ALARM]}).encode()
            self.assertEqual(alarms.read_alarm("localhost"), ("预处理规划位置接近肩奇异点", ALARM))
            http.return_value.request.assert_called_once_with("GET", "/protocol/getAlarm")
            http.return_value.close.assert_called_once()
            for entries in ([], [ALARM, None], [dict(ALARM, id="1")], [dict(ALARM, description="")],
                            [dict(ALARM, timestamp=None)], [None]):
                response.read.return_value = json.dumps({"errMsg": entries}).encode()
                self.assertIsNone(alarms.read_alarm("localhost")[1])
            response.read.return_value = b"{}"
            self.assertEqual(alarms.read_alarm("localhost"), ("", None))
            response.status = 503
            with self.assertRaises(ValueError):
                alarms.read_alarm("localhost")

    def test_alarm_snapshot(self):
        """Keep mixed alarm records intact, including the non-leading identities."""
        with patch.object(alarms, "HTTPConnection") as http:
            response = http.return_value.getresponse.return_value
            response.status = 200
            response.read.return_value = json.dumps({"errMsg": [ESTOP, ALARM]}).encode()
            title, records = alarms.read_alarm("localhost")
            self.assertIn("共 2 条", title)
            self.assertEqual(records, (ESTOP, ALARM))
            response.read.return_value = json.dumps({"errMsg": [dict(ESTOP, date=None)]}).encode()
            self.assertIsNone(alarms.read_alarm("localhost")[1])

    def test_disabled_general_clear(self):
        """Accept 134 once while disabled and never enable or resume the robot."""
        fault = dict(ALARM, id=134, description="机器人无法保持静止")
        self.recovery.reader.poll.return_value = ("134", fault, True)
        self.assertEqual(self.tick(count=22), "ALARM ONSITE")
        self.frame.enabled = False
        self.hold()
        self.socket.recv.return_value = b"0,{},ClearError();"
        self.assertEqual(self.tick(MENU, L3), "CLEARING")
        self.frame.mode, self.frame.error = 4, False
        self.assertEqual(self.tick(), "")
        self.socket.sendall.assert_called_once_with(b"ClearError()")

    def test_pending_payload_clear(self):
        """Allow one manual 134 clear before EnableRobot has installed the tool data."""
        fault = dict(ALARM, id=134, description="机器人无法保持静止")
        self.recovery.reader.poll.return_value = ("134", fault, True)
        self.frame.enabled = False
        self.frame.expected_payload = (1.712, 0., 2.6, 115.9)
        self.frame.payload = (0.,) * 4
        self.hold()
        self.assertTrue(alarms.stationary(self.frame))
        self.socket.recv.return_value = b"0,{},ClearError();"
        self.assertEqual(self.tick(MENU, L3), "CLEARING")
        self.frame.mode, self.frame.error = 4, False
        self.assertEqual(self.tick(), "")
        self.socket.sendall.assert_called_once_with(b"ClearError()")

    def test_mixed_clear(self):
        """Require disabled drives and released stops before clearing a batch."""
        self.recovery.reader.poll.return_value = ("Mixed", (ALARM, ESTOP), True)
        self.assertEqual(self.tick(count=22), "ALARM ONSITE")
        self.frame.enabled = self.frame.safety_stops_released = False
        self.assertEqual(self.tick(MENU, L3, count=35), "CHECK SAFETY")
        self.frame.safety_stops_released = True
        self.hold()
        self.socket.recv.return_value = b"0,{},ClearError();"
        self.assertEqual(self.tick(MENU, L3), "CLEARING")
        self.socket.sendall.assert_called_once_with(b"ClearError()")

    def test_changed_batch(self):
        """Cancel the gesture when only the second alarm changes."""
        self.frame.enabled = False
        self.recovery.reader.poll.return_value = ("Mixed", (ESTOP, ALARM), True)
        self.hold()
        self.recovery.reader.poll.return_value = ("Mixed", (ESTOP, dict(ALARM, timestamp=999)), True)
        self.tick(MENU, L3, count=35)
        self.socket.sendall.assert_not_called()

    def released_button(self):
        """Simulate a latched button alarm after physical release with drives disabled."""
        self.recovery.reader.poll.return_value = (ESTOP["description"], ESTOP, True)
        self.frame.enabled = False
        self.frame.safety_stops_released = True

    def test_button_clear_only(self):
        """Require a new gesture after release and transmit only one ClearError."""
        self.released_button()
        self.frame.safety_stops_released = False
        self.assertEqual(self.tick(MENU, L3, count=110), "CHECK SAFETY")
        self.frame.safety_stops_released = True
        self.assertEqual(self.tick(MENU, L3, count=110), "ALARM RELEASE")
        self.connect.assert_not_called()
        self.hold()
        self.socket.recv.return_value = b"0,{},ClearError();"
        self.assertEqual(self.tick(MENU, L3), "CLEARING")
        self.frame.error, self.frame.mode = False, 4
        self.assertEqual(self.tick(), "")
        self.socket.sendall.assert_called_once_with(b"ClearError()")

    def test_button_reassertion(self):
        """Cancel a pending transaction if a stop is asserted during the final lookup."""
        self.released_button()
        self.hold()
        self.frame.safety_stops_released = False
        self.assertEqual(self.tick(MENU, L3), "CHECK SAFETY")
        self.socket.close.assert_called_once()
        self.frame.safety_stops_released = True
        self.tick(MENU, L3, count=120)
        self.socket.sendall.assert_not_called()
        self.connect.assert_called_once()

    def test_button_enabled(self):
        """Reject an enabled controller even after the button has been released."""
        self.released_button()
        self.frame.enabled = True
        self.tick(count=22)
        self.assertEqual(self.tick(MENU, L3, count=110), "ALARM ONSITE")
        self.connect.assert_not_called()

    def test_button_no_followup_when_enabled(self):
        """Treat unexpected enable after acknowledgement as an unconfirmed clear."""
        self.released_button()
        self.hold()
        self.socket.recv.return_value = b"0,{},ClearError();"
        self.assertEqual(self.tick(MENU, L3), "CLEARING")
        self.frame.mode, self.frame.error, self.frame.enabled = 5, False, True
        self.assertEqual(self.tick(), "CLEAR FAILED")
        self.socket.sendall.assert_called_once_with(b"ClearError()")

    def test_no_motion_authority(self):
        """Forbid enabling, claiming, disabling early or repeating a failed command."""
        channel = AlarmChannel("localhost")
        for command in (channel.enable, channel.request_control, channel.disable_after_clear):
            with self.assertRaises(Rejected):
                command()
        self.socket.sendall.assert_not_called()
        self.socket.recv.side_effect = TimeoutError()
        with self.assertRaises(OSError):
            channel.clear_error()
        for command in (channel.clear_error, channel.disable_after_clear):
            with self.assertRaises(Rejected):
                command()
        self.socket.sendall.assert_called_once_with(b"ClearError()")
        self.assertFalse(channel.owned)

    def test_enabled_alarm(self):
        """Require a new lookup and fresh quiet feedback between the two commands."""
        self.hold()
        self.recovery.reader.poll.return_value = ("Alarm", ALARM, False)
        self.assertEqual(self.tick(MENU, L3, count=10), "ALARM CHECK")
        self.socket.sendall.assert_not_called()
        self.recovery.reader.poll.return_value = ("Alarm", ALARM, True)
        self.socket.recv.side_effect = [b"0,{},ClearError();", b"0,{},DisableRobot();"]
        self.assertEqual(self.tick(MENU, L3), "CLEARING")
        self.tick(MENU, L3, count=5)
        self.frame.error, self.frame.mode = False, 5
        self.tick(count=15)
        self.socket.sendall.assert_called_once_with(b"ClearError()")
        self.now += .005
        self.assertEqual(self.tick(), "DISABLE REQUEST")
        self.assertEqual(self.check.call_count, 2)
        self.assertEqual([c.args[0] for c in self.socket.sendall.call_args_list],
                         [b"ClearError()", b"DisableRobot()"])
        with self.assertRaises(Rejected):
            self.recovery.channel.disable_after_clear()

    def test_clear_with_deflected_sticks(self):
        """Keep counting Menu+L3 when clicking the stick changes its position."""
        self.frame.enabled = False
        self.assertEqual(self.tick(count=22, axes=joints(.7)), "ALARM READY")
        self.tick(MENU, axes=joints(.8))
        self.tick(MENU, L3, count=25, axes=joints(-.5))
        self.socket.sendall.assert_not_called()
        self.socket.recv.return_value = b"0,{},ClearError();"
        self.tick(MENU, L3, count=5, axes=(.8, .5, -.4, .3, 0., 0.))
        self.socket.sendall.assert_called_once_with(b"ClearError()")

    def test_disabled_alarm(self):
        """Skip disable when the controller reports that drives are already off."""
        self.frame.enabled = False
        self.hold()
        self.socket.recv.return_value = b"0,{},ClearError();"
        self.tick(MENU, L3)
        self.frame.error, self.frame.mode = False, 4
        self.assertEqual(self.tick(), "")
        self.socket.sendall.assert_called_once_with(b"ClearError()")

    def test_blocked_or_held(self):
        """Never count a preexisting chord or a gesture while the robot is active."""
        self.tick(MENU, L3, count=120)
        for key, value in (("collision", True), ("paused", True), ("inactive", False),
                           ("velocity", joints(.1)), ("unloaded", False), ("tcp", None)):
            saved = getattr(self.frame, key)
            self.tick(count=22)
            setattr(self.frame, key, value)
            self.tick(MENU, L3, count=105)
            setattr(self.frame, key, saved)
        self.tick(count=22)
        self.tick(MENU, L3, count=20)
        self.tick(MENU, L3, available=False)
        self.tick(MENU, L3, count=130)
        self.connect.assert_not_called()

    def test_pause_before_l3(self):
        """Preserve neutral readiness across a pause between Menu and L3."""
        self.assertEqual(self.tick(count=22), "ALARM READY")
        self.tick(MENU, count=3)
        self.frame.paused = True
        self.assertEqual(self.tick(MENU), "ALARM WAIT")
        self.assertEqual(self.tick(MENU, L3), "ALARM STABILIZING")
        self.frame.paused = False
        self.assertEqual(self.tick(MENU, L3, count=24), "HOLD MENU+L3")
        self.connect.assert_not_called()
        self.assertEqual(self.tick(MENU, L3), "ALARM CHECK")
        self.socket.recv.return_value = b"0,{},ClearError();"
        self.assertEqual(self.tick(MENU, L3), "CLEARING")
        self.socket.sendall.assert_called_once_with(b"ClearError()")

    def test_menu_prefix_expires(self):
        """Do not accept L3 after a prolonged pause with only Menu held."""
        self.tick(count=22)
        self.frame.paused = True
        self.tick(MENU, count=60)
        self.frame.paused = False
        self.assertEqual(self.tick(MENU, L3, count=45), "ALARM RELEASE")
        self.connect.assert_not_called()

    def test_initial_pause_blocks_chord(self):
        """Reject a chord started before the first confirmed quiet interval."""
        self.frame.paused = True
        self.tick(count=22)
        self.tick(MENU, L3, count=3)
        self.frame.paused = False
        self.assertEqual(self.tick(MENU, L3, count=45), "ALARM RELEASE")
        self.connect.assert_not_called()

    def test_pause_during_hold(self):
        """Keep the original hold time across a brief pause without sending early."""
        self.tick(count=22)
        self.tick(MENU, L3, count=2)
        self.frame.paused = True
        self.assertEqual(self.tick(MENU, L3), "ALARM STABILIZING")
        self.frame.paused = False
        self.assertEqual(self.tick(MENU, L3, count=22), "HOLD MENU+L3")
        self.connect.assert_not_called()
        self.assertEqual(self.tick(MENU, L3), "ALARM CHECK")
        self.socket.sendall.assert_not_called()

    def test_pause_during_lookup(self):
        """Requalify the queue and repeat the lookup before a single clear."""
        self.hold()
        self.frame.paused = True
        self.assertEqual(self.tick(MENU, L3), "ALARM STABILIZING")
        self.socket.close.assert_called_once()
        self.frame.paused = False
        self.assertEqual(self.tick(MENU, L3, count=15), "ALARM STABILIZING")
        self.assertEqual(self.tick(MENU, L3), "ALARM CHECK")
        self.assertEqual(self.connect.call_count, 2)
        self.recovery.reader.poll.return_value = ("Alarm", ALARM, False)
        self.assertEqual(self.tick(MENU, L3), "ALARM CHECK")
        self.socket.sendall.assert_not_called()
        self.recovery.reader.poll.return_value = ("Alarm", ALARM, True)
        self.socket.recv.return_value = b"0,{},ClearError();"
        self.assertEqual(self.tick(MENU, L3), "CLEARING")
        self.socket.sendall.assert_called_once_with(b"ClearError()")

    def test_pause_cancellation(self):
        """Prevent delayed clears after release, movement or a sustained pause."""
        for reason in ("release", "motion", "timeout"):
            with self.subTest(reason=reason):
                self.tick(count=22)
                self.tick(MENU, L3, count=23)
                self.frame.paused = True
                self.assertEqual(self.tick(MENU, L3, count=5), "ALARM STABILIZING")
                if reason == "release":
                    self.tick()
                elif reason == "motion":
                    self.frame.inactive = False
                    self.tick(MENU, L3)
                    self.frame.inactive = True
                else:
                    self.tick(MENU, L3, count=55)
                self.frame.paused = False
                self.assertEqual(self.tick(MENU, L3, count=45), "ALARM RELEASE")
                self.connect.assert_not_called()

    def test_changed_alarm(self):
        """Drop the entire chord when the controller reports another incident."""
        self.hold()
        self.recovery.reader.poll.return_value = ("Alarm", dict(ALARM, timestamp=456), True)
        self.tick(MENU, L3, count=110)
        self.socket.close.assert_called_once()
        self.socket.sendall.assert_not_called()

    def test_unconfirmed_clear(self):
        """Do not disable or replay if the acknowledged alarm remains present."""
        self.hold()
        self.socket.recv.return_value = b"0,{},ClearError();"
        self.tick(MENU, L3)
        self.assertEqual(self.tick(MENU, L3, count=101), "CLEAR FAILED")
        self.socket.sendall.assert_called_once_with(b"ClearError()")

    def test_activity_after_clear(self):
        """Abort the optional disable when activity starts after the clear."""
        self.hold()
        self.socket.recv.return_value = b"0,{},ClearError();"
        self.tick(MENU, L3)
        self.frame.error, self.frame.mode, self.frame.inactive = False, 5, False
        self.assertEqual(self.tick(), "CLEAR FAILED")
        self.socket.sendall.assert_called_once_with(b"ClearError()")


class DashboardTest(unittest.TestCase):
    """Verify wire formatting, acknowledgements and session ownership on a fake socket."""

    def setUp(self):
        """Prevent network access and capture all commands emitted by one session."""
        self.sock = Mock()
        with patch("socket.create_connection", return_value=self.sock) as connect:
            self.client = Dashboard("localhost")
            connect.assert_called_once_with(("localhost", 29999), timeout=1.)

    def test_session(self):
        """Parse fragmented replies and preserve absolute multi-turn angles."""
        goal = joints(math.radians(356.4))
        command = b"ServoJ(356.400000," + b"0.000000," * 5 + b"t=0.025000)"
        commands = [b"RequestControl()", b"EnableRobot()", command, b"Stop()", b"DisableRobot()"]
        self.sock.recv.side_effect = [b"0,{", b"},RequestControl();"] + [
            b"0,{123}," + c + b";" for c in commands[1:]]
        self.client.request_control()
        self.client.enable()
        self.client.move(goal)
        self.client.stop()
        self.client.stop()
        self.client.disable()
        self.client.disable()
        self.assertFalse(self.client.owned)
        self.assertEqual([call.args[0] for call in self.sock.sendall.call_args_list], commands)

    def test_checked_payload(self):
        """Verify all five arguments through the real SDK against a mock socket."""
        from dobot_nova5_moveit.teleoperation.payload import load_payload

        profile = Path(__file__).resolve().parents[1] / "config/teleoperation/ctag2f120d_418_01.yaml"
        with self.assertRaises(ValueError):
            load_payload(profile, live=True)
        values = load_payload(profile, live=False)
        command = b"EnableRobot(1.712000,0.000000,2.600000,115.900000,1)"
        self.sock.recv.return_value = b"0,{}," + command + b";"
        self.client.enable(values)
        self.sock.sendall.assert_called_once_with(command)

    def test_official_sdk_never_replays(self):
        """Exercise Dobot's real ServoP method while forbidding SDK reconnection."""
        from dobot_nova5_moveit.teleoperation.sdk import official_sdk

        self.assertIsInstance(self.client._api, official_sdk().DobotApiDashboard)
        self.client.owned = True
        self.sock.sendall.side_effect = TimeoutError()
        with patch.object(official_sdk().DobotApi, "reConnect") as reconnect:
            with self.assertRaises(OSError):
                self.client.move_pose(ZERO)
            reconnect.assert_not_called()
        self.sock.sendall.assert_called_once()

    def test_idle_channel(self):
        """Reject unowned, busy and disconnected channels without probing the robot."""
        with patch("select.select", return_value=([], [], [])) as poll:
            self.assertFalse(self.client.idle_channel())
            self.client.owned = True
            self.assertTrue(self.client.idle_channel())
            poll.assert_called_once_with([self.sock], [], [self.sock], 0)
            self.client.moving = True
            self.assertFalse(self.client.idle_channel())
            self.client.moving = False
            self.client.stop_pending = True
            self.assertFalse(self.client.idle_channel())
            self.client.stop_pending = False
            poll.return_value = ([self.sock], [], [])
            self.assertFalse(self.client.idle_channel())
            poll.return_value = ([], [], [self.sock])
            self.assertFalse(self.client.idle_channel())
        self.sock.sendall.assert_not_called()
        self.sock.recv.assert_not_called()

    def test_wire_precision_at_limits(self):
        """Keep every formatted endpoint within one microdegree on the legal side."""
        self.client.owned = True
        with patch.object(self.client, "_call") as transmit:
            for goals in zip(*LIMITS):
                self.client.move(goals)
                command = transmit.call_args.args[0]
                values = map(float, command.removeprefix("ServoJ(").split(",")[:6])
                for value, goal, (low, high) in zip(values, goals, LIMITS, strict=True):
                    self.assertTrue(low <= math.radians(value) <= high)
                    self.assertLessEqual(abs(math.degrees(goal)-value), 1e-6)

    def test_cartesian_session(self):
        """Send exactly the Cartesian wire values and forbid sending during Stop."""
        pose = (120., -200., 350., 6., -40., 90.)
        command = b"ServoP(120.000000,-200.000000,350.000000,6.000000,-40.000000,90.000000,t=0.030000)"
        with self.assertRaises(ValueError):
            self.client.move_pose(pose)
        self.client.owned = True
        for invalid in (pose[:5], joints(math.inf)):
            with self.assertRaises(ValueError):
                self.client.move_pose(invalid)
        self.sock.recv.side_effect = [b"0,{},", command + b";", b"0,{},Stop();"]
        self.client.move_pose(pose)
        self.assertTrue(self.client.poll_pose())
        self.client.stop()
        with self.assertRaises(OSError):
            self.client.move_pose(pose)
        self.assertTrue(self.client.poll_stop())
        self.assertEqual([c.args[0] for c in self.sock.sendall.call_args_list], [command, b"Stop()"])

    def test_late_pose_before_stop(self):
        """Drain exactly the pending echo even across partial and coalesced reads."""
        self.client.owned = True
        self.client.move_pose(ZERO)
        point = self.sock.sendall.call_args.args[0]
        self.sock.recv.side_effect = [b"0,{392},Ser", BlockingIOError(),
                                     point[3:] + b";", BlockingIOError(), b"0,{},Stop();"]
        self.assertFalse(self.client.poll_pose())
        with self.assertRaises(OSError):
            self.client.move_pose(ZERO)
        self.client.stop()
        self.assertFalse(self.client.poll_stop())
        self.assertTrue(self.client.poll_stop())
        self.assertEqual(self.sock.sendall.call_count, 2)

    def test_disable_with_outstanding_pose(self):
        """Send urgent Stop and disable before waiting for the delayed ServoP."""
        self.client.owned = True
        self.client.move_pose(ZERO)
        point = self.sock.sendall.call_args.args[0]
        self.client.stop()
        self.sock.recv.assert_not_called()
        self.sock.recv.return_value = b"0,{392}," + point + b";0,{},Stop();0,{},DisableRobot();"
        self.client.disable()
        self.assertFalse(self.client.owned)
        self.assertEqual([c.args[0] for c in self.sock.sendall.call_args_list],
                         [point, b"Stop()", b"DisableRobot()"])

    def test_wrong_late_pose(self):
        """Never treat an unrelated response as the outstanding command."""
        self.client.owned = True
        self.client.move_pose(ZERO)
        self.client.stop()
        self.sock.recv.return_value = b"0,{},ServoP(123);0,{},Stop();"
        with self.assertRaisesRegex(OSError, "Unmatched Stop"):
            self.client.poll_stop()

    def test_cartesian_failure(self):
        """Never replay, fall back to joints or assume an unacknowledged point stopped."""
        self.client.owned = True
        for result in (b"", TimeoutError(), b"0,{},ServoJ();", b"-1,{},ServoP(" + b"0.000000," * 6 + b"t=0.030000);"):
            self.sock.reset_mock()
            self.sock.recv.side_effect = [result, b"0,{},Stop();"]
            self.client.move_pose(ZERO)
            with self.assertRaises((OSError, Rejected)):
                self.client.poll_pose()
            self.assertTrue(self.client.moving)
            self.client.stop()
            self.assertTrue(self.client.poll_stop())
            self.assertEqual(self.sock.sendall.call_count, 2)
            self.sock.sendall.assert_called_with(b"Stop()")

    def test_no_ownership(self):
        """Avoid implicit startup commands, attempts to move or disabling another session."""
        self.client.stop()
        self.client.disable()
        with self.assertRaises(ValueError):
            self.client.move(ZERO)
        self.sock.sendall.assert_not_called()
        self.sock.recv.return_value = b"-2,{},EnableRobot();"
        with self.assertRaises(Rejected):
            self.client.enable()
        self.client.disable()
        self.sock.sendall.assert_called_once_with(b"EnableRobot()")

    def test_bad_acknowledgements(self):
        """Reject mismatches, oversized data, extra replies and truncated responses."""
        for data in (b"0,{},Stop();", b"bad;", b"x"*4096, b"0,{},EnableRobot();extra;", b""):
            self.sock.recv.return_value = data
            with self.assertRaises(OSError):
                self.client.enable()
            self.assertFalse(self.client.owned)

    def test_no_retry(self):
        """Treat a lost ServoJ response as possible motion and never replay the point."""
        self.sock.recv.side_effect = [b"0,{},EnableRobot();", TimeoutError(), b"0,{},Stop();"]
        self.client.enable()
        with self.assertRaises(TimeoutError):
            self.client.move(ZERO)
        self.assertTrue(self.client.moving)
        self.client.stop()
        self.assertEqual(self.sock.sendall.call_count, 3)
        self.sock.sendall.assert_called_with(b"Stop()")

    def test_poll_stop(self):
        """Poll fragmented replies without blocking, retrying or sending motion."""
        self.client.owned = self.client.moving = True
        self.sock.recv.side_effect = [BlockingIOError(), b"0,{},St", BlockingIOError(), b"op();"]
        self.client.stop()
        self.sock.recv.assert_not_called()
        self.assertFalse(self.client.poll_stop())
        self.sock.settimeout.assert_called_with(0.)
        with self.assertRaises(OSError):
            self.client.move(ZERO)
        self.assertFalse(self.client.poll_stop())
        self.assertTrue(self.client.poll_stop())
        self.assertTrue(self.client.owned)
        self.sock.sendall.assert_called_once_with(b"Stop()")

    def test_disable_during_stop(self):
        """Send disable immediately and parse coalesced replies in request order."""
        self.client.owned = self.client.moving = True
        self.sock.recv.side_effect = [b"0,", BlockingIOError(), b"{},Stop();0,{},DisableRobot();"]
        self.client.stop()
        self.assertFalse(self.client.poll_stop())
        self.client.disable()
        self.assertFalse(self.client.owned)
        self.assertFalse(self.client.stop_pending)
        self.assertEqual([call.args[0] for call in self.sock.sendall.call_args_list],
                         [b"Stop()", b"DisableRobot()"])

    def test_stop_rejected(self):
        """Surface a rejected Stop and still accept a separate disable reply."""
        self.client.owned = self.client.moving = True
        self.sock.recv.side_effect = [b"-1,{},Stop();", b"0,{},DisableRobot();"]
        self.client.stop()
        with self.assertRaisesRegex(Rejected, "Stop"):
            self.client.poll_stop()
        self.client.disable()
        self.assertFalse(self.client.owned)

    def test_stop_is_not_disable(self):
        """Never infer successful disable from a delayed Stop reply alone."""
        self.client.owned = self.client.moving = True
        self.sock.recv.side_effect = [b"0,{},Stop();", TimeoutError()]
        self.client.stop()
        with self.assertRaisesRegex(TimeoutError, "DisableRobot"):
            self.client.disable()
        self.assertTrue(self.client.owned)
