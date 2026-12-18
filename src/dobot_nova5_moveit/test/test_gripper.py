"""Exercise gripper I/O without any real controller, ROS graph or gamepad."""

from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

import numpy as np
import yaml

from dobot_nova5_moveit.teleoperation import feedback
from dobot_nova5_moveit.teleoperation.gripper import GripperChannel, GripperSession, Rejected
from dobot_nova5_moveit.teleoperation.mapping import A, B, LB, MENU, X
from dobot_nova5_moveit.teleoperation.sdk import official_sdk


SETTINGS = yaml.safe_load((Path(__file__).resolve().parents[1] / "config/teleoperation/xbox.yaml").read_text())


def disabled():
    """Reproduce the open-gripper baseline as a validated SDK record."""
    raw = np.zeros(1, dtype=official_sdk().MyType)
    raw["len"], raw["TimeStamp"], raw["TestValue"] = 1440, 101, feedback.MAGIC
    raw["RobotMode"], raw["SafetyState"] = 4, 127
    raw["DigitalInputs"], raw["DigitalOutputs"] = 1, 0
    return feedback.decode(raw.tobytes(), 1)


class GripperTest(unittest.TestCase):
    """Inject 50 Hz controller samples and simulate independent output readback."""

    def setUp(self):
        """Build a session with a fake channel and monotonic test clock."""
        self.now = 1.
        self.frame = disabled()
        self.channel = Mock()
        self.session = GripperSession(SETTINGS, "unused", channel=self.channel, clock=lambda: self.now)

    def step(self, keys=(), lt=0., rt=0., count=1, age=0., single=True):
        """Deliver a single key combination with advancing control timestamps."""
        for _ in range(count):
            self.now += .02
            axes = (0., 0., 0., 0., lt, rt)
            buttons = [int(i in keys) for i in range(15)]
            self.session.receive(axes, buttons, self.now-age, (1, self.now, self.frame), single)
        return self.session.snapshot()["state"]

    def authorize(self):
        """Request the TCP connection deliberately and release all shortcuts."""
        self.step()
        self.step([MENU, X], count=79)
        self.assertEqual(self.step(), "ready")
        self.assertEqual(self.step([LB]), "select")

    def test_no_implicit_request(self):
        """Allow no startup, trigger-only, arm-enable or short-hold transactions."""
        self.assertEqual(self.step(), "locked")
        self.assertEqual(self.session.snapshot()["io"], (1, 0, 0, 0))
        self.step([LB])
        self.step([LB], rt=1.)
        self.step()
        self.step([MENU, A], count=110)
        self.step()
        self.step([MENU, X], count=65)
        self.channel.assert_not_called()

    def test_bluetooth_initial_axes(self):
        """Show why a newly connected pad with stuck SDL axes cannot request control."""
        self.step()
        for _ in range(100):
            self.now += .02
            self.session.receive((1., 0., 1., 1., 0., 0.),
                                 [int(i in (MENU, X)) for i in range(15)],
                                 self.now, (1, self.now, self.frame))
        self.assertEqual(self.session.snapshot()["state"], "center")
        self.channel.assert_not_called()
        self.authorize()

    def test_once_each_direction(self):
        """Require a new LB edge and distinguish DI changes from DO confirmation."""
        self.authorize()
        self.step([LB], rt=.55)
        self.channel.return_value.select.assert_not_called()
        self.assertEqual(self.step([LB], rt=.7), "pending")
        self.frame = replace(self.frame, digital_inputs=2)
        self.assertEqual(self.step([LB], rt=1.), "pending")
        self.frame = replace(self.frame, digital_outputs=1)
        self.assertEqual(self.step([LB], rt=1., count=25), "release")
        self.step([LB])
        self.step([LB], lt=.9)
        self.channel.return_value.select.assert_called_once_with(1)
        self.step()
        self.step([LB])
        self.assertEqual(self.step([LB], lt=1.), "pending")
        self.frame = replace(self.frame, digital_outputs=0)
        self.assertEqual(self.step(), "ready")
        self.step([B])
        self.channel.return_value.close.assert_called_once()
        self.assertEqual([c.args for c in self.channel.return_value.select.call_args_list], [(1,), (0,)])

    def test_mixed_and_held_triggers(self):
        """Ignore unchanged outputs, both triggers and trigger-first presses."""
        self.authorize()
        self.step([LB], lt=.8)
        self.step()
        self.step(rt=1.)
        self.step([LB], rt=1.)
        self.step()
        self.step([LB])
        self.step([LB], lt=1., rt=1.)
        self.step([LB], rt=1.)
        self.channel.return_value.select.assert_not_called()

    def test_interlocks(self):
        """Block and revoke TCP on any unsafe feedback or unexpected output."""
        for field, value in (("mode", 5), ("enabled", True), ("inactive", False), ("error", True),
                             ("collision", True), ("paused", True), ("safety_stops_released", False),
                             ("velocity", (.1,)*6), ("digital_outputs", 2), ("digital_outputs", 1)):
            with self.subTest(field=field, value=value):
                self.authorize()
                self.frame = replace(self.frame, **{field: value})
                self.step([LB], rt=.9)
                self.assertFalse(self.session.link)
                self.frame = disabled()
        self.channel.return_value.select.assert_not_called()

    def test_stale_and_duplicate_sources(self):
        """Drop authorization after bad samples and never act on a held reconnect."""
        self.authorize()
        self.step([LB], rt=1., single=False)
        self.assertFalse(self.session.link)
        self.authorize()
        self.step([LB], rt=1., age=.3)
        self.assertFalse(self.session.link)
        self.authorize()
        self.now += .25
        self.step([LB], rt=1.)
        self.assertFalse(self.session.link)
        self.authorize()
        self.session.observe((1, self.now-.12, self.frame))
        self.assertIsNone(self.session.snapshot()["io"])
        self.step([LB], rt=1.)
        self.assertFalse(self.session.link)
        self.authorize()
        self.session.observe((2, self.now, self.frame))
        self.assertFalse(self.session.link)
        self.channel.return_value.select.assert_not_called()

    def test_missing_confirmation(self):
        """Unconfirmed DO feedback cannot cause a retry or an automatic rollback."""
        self.authorize()
        self.step([LB], rt=1., count=40)
        self.assertEqual(self.session.fault, "unconfirmed")
        self.assertFalse(self.session.link)
        self.channel.return_value.select.assert_called_once_with(1)

    def test_ambiguous_send(self):
        """Close on a lost reply without resetting or replaying a physical output."""
        self.authorize()
        self.channel.return_value.select.side_effect = TimeoutError()
        self.step([LB], rt=1., count=35)
        self.assertFalse(self.session.link)
        self.assertEqual(self.session.fault, "unknown")
        self.channel.return_value.select.assert_called_once_with(1)

    def test_sdk_whitelist(self):
        """Pass only the requested exact SDK messages to the simulated socket."""
        with patch("socket.create_connection") as connect:
            sock = connect.return_value
            sock.recv.side_effect = [b"0,{},RequestControl();", b"0,{},DOInstant(1,1);",
                                     b"0,{},DOInstant(1,0);"]
            link = GripperChannel("unused")
            with self.assertRaises(Rejected):
                link.select(1)
            link.request_control()
            for operation in (link.enable, link.request_control, lambda: link._api.DOInstant(2, 0),
                              lambda: link._api.DO(1, 1), lambda: link._api.Stop()):
                with self.assertRaises(Rejected):
                    operation()
            link.select(1)
            link.select(0)
            link.close()
            self.assertEqual([c.args[0] for c in sock.sendall.call_args_list],
                             [b"RequestControl()", b"DOInstant(1,1)", b"DOInstant(1,0)"])
