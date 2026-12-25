"""Exercise measured recording and ordered replay without opening hardware."""

import math
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from dobot_nova5_moveit.teleoperation.guard import MotionStop
from dobot_nova5_moveit.teleoperation.mapping import LB, RB, VIEW, A, X, MENU, ZERO
from dobot_nova5_moveit.teleoperation.recording import Recorder, Replay, Take

LIMITS = ((-3., 3.),)*6
SPEED = .3


def buttons(*keys):
    """Build an SDL button vector."""
    return [int(i in keys) for i in range(15)]


def feedback(position=1000):
    """Return an idle authorized CTAG serial observation."""
    return dict(control=True, state="ready", fault="", feedback=dict(speed=0, position=position),
                direction="min", limits=(0, 12000), target=None, speed=10, torque=25)


def demo():
    """Represent a close that stopped on contact followed by a partial opening."""
    samples = [(i*.05, (i*.003,)*6, pos, target, i == 3)
               for i, (pos, target) in enumerate([(1000, None), (1000, 12000), (2000, 12000),
                                                  (3500, None), (3500, 0), (2200, 0), (1500, None)])]
    return dict(profile={"format": "nova5-ctag-v1"}, samples=samples)


class RecordingTest(unittest.TestCase):
    """Verify file persistence, time alignment, interlocks and gesture edges."""

    def setUp(self):
        """Use an isolated recording directory in every case."""
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.directory = Path(folder.name)
        self.rec = Recorder(LIMITS, Mock(), self.directory)
        self.frame = SimpleNamespace(position=ZERO, velocity=ZERO)

    def test_record_reload(self):
        """Save only measured samples and preserve partial openings across restart."""
        for i, (stamp, q, pos, target, torque) in enumerate(demo()["samples"]):
            report = feedback(pos)
            report.update(target=target, state="torque_stop" if torque else
                          ("moving" if target is not None else "ready"))
            self.frame.position = q
            self.rec.buttons(ZERO, buttons(), True)
            if i in (0, 6):
                self.rec.buttons(ZERO, buttons(MENU, VIEW) if i == 0 else buttons(VIEW), True)
            self.rec.update(stamp, self.frame, report, SPEED, True)
        for _ in range(100):
            if not self.rec.saving:
                break
            time.sleep(.01)
        saved = Recorder(LIMITS, Mock(), self.directory).latest
        self.assertEqual(saved.samples, [row[:3] for row in demo()["samples"]])
        self.assertTrue(not list(self.directory.glob("*.tmp")))

    def test_playback(self):
        """Restore the gripper before arm return, then reproduce both strokes."""
        report = feedback(5000)
        self.frame.position = (.12,)*6
        play = Replay(Take(demo(), LIMITS), self.frame.position, 0., SPEED)
        self.assertIsNone(play.step(.01, report))
        self.assertEqual(play.target, 1000)
        self.assertEqual(play.elapsed, 0.)
        targets = []
        for i in range(1, 201):
            report["feedback"]["position"] = play.target
            goal = play.step(.01+i*.03, report)
            if goal is not None:
                self.assertLessEqual(abs(goal[0]-self.frame.position[0]), .3*.025+1e-8)
                self.frame.position = goal
            if not targets or targets[-1] != play.target:
                targets.append(play.target)
            if play.done:
                break
        self.assertTrue(play.done)
        self.assertEqual(targets, [1000, 2000, 3500, 2200, 1500])
        self.assertAlmostEqual(self.frame.position[0], .018)

    def test_no_intermediate_wait(self):
        """Stream the next target while moving and retain final arrival confirmation."""
        take = Take(dict(samples=[(0., ZERO, 11070), (.05, ZERO, 11088),
                                  (.1, ZERO, 11202)]), LIMITS)
        play = Replay(take, ZERO, 0., SPEED)
        play.step(.01, feedback(11070))
        report = dict(feedback(11069), state="reached", reached_target=11070)
        play.step(.07, report)
        self.assertEqual(play.target, 11088)
        moving = dict(feedback(11075), state="moving", target=11088)
        moving["feedback"]["speed"] = 10
        play.step(.14, moving)
        self.assertEqual(play.target, 11202)
        self.assertEqual(play.index, 2)
        play.step(.21, moving)
        self.assertFalse(play.done)
        play.step(.28, dict(feedback(11201), state="reached", reached_target=11202))
        self.assertTrue(play.done)

    def test_contact(self):
        """Let the arm finish closing samples on contact and allow the next opening."""
        play = Replay(Take(demo(), LIMITS), ZERO, 0., SPEED)
        report = feedback(1000)
        sent = []
        for i in range(25):
            if play.target == 3500:
                report["state"] = "torque_stop"
                report["feedback"]["position"] = 2300
            else:
                report = feedback(play.target)
            goal = play.step(i*.06, report)
            if goal is not None:
                sent.append(goal)
            if play.done:
                break
        self.assertTrue(play.done)
        self.assertEqual(sent, [row[1] for row in demo()["samples"]])

    def test_invalid_samples(self):
        """Reject invalid joints, unordered times and invalid openings."""
        for index, bad in [(0, 0.), (1, (math.nan,)*6), (1, (4.,)*6), (2, -1)]:
            data = demo()
            row = list(data["samples"][1])
            row[index] = bad
            data["samples"][1] = row
            with self.assertRaises((ValueError, RuntimeError)):
                Take(data, LIMITS)

    def test_clock_reset_and_interruption(self):
        """Keep the last completed demonstration after a clock reset or aborted take."""
        with patch("time.time_ns", side_effect=[200, 100]):
            self.rec._save(demo())
            other = demo()
            other["samples"][-1] = (.3, ZERO, 2750, None, False)
            self.rec._save(other)
        self.rec.action = "record"
        self.rec.update(0., self.frame, feedback(), SPEED, True)
        self.rec.cancel()
        saved = Recorder(LIMITS, Mock(), self.directory).latest
        self.assertEqual(saved.samples[-1][2], 2750)

    def test_legacy_and_lost_feedback(self):
        """Ignore legacy settings while preserving the shared link failure response."""
        self.rec.latest = Take(demo(), LIMITS)
        self.rec.action = "play"
        self.rec.update(0., self.frame, feedback(), SPEED, False)
        with self.assertRaisesRegex(MotionStop, "REPLAY GRIP"):
            self.rec.play.step(.02, {"state": "stale"})

    def test_replay_trigger_only(self):
        """Allow off-center sticks and extra keys, but reject a pulled trigger."""
        for trigger in (0., .9):
            self.rec.buttons(ZERO, buttons(), False)
            self.rec.buttons(ZERO, buttons(RB), False)
            self.rec.buttons((1., -.5, .3, .8, trigger, 0.), buttons(RB, VIEW, X), False)
            self.assertEqual(self.rec.action, None if trigger else "play")
            self.rec.cancel()

    def test_view_gestures(self):
        """Consume held View only once and never play while a take is active."""
        self.rec.buttons(ZERO, buttons(), True)
        self.rec.buttons(ZERO, buttons(MENU, VIEW), True)
        self.rec.update(0., self.frame, feedback(), SPEED, True)
        self.assertIsNotNone(self.rec.data)
        for keys in [(VIEW,), (), (RB,), (RB, VIEW), (VIEW,), (), (LB,), (LB, VIEW)]:
            self.rec.buttons(ZERO, buttons(*keys), True)
            self.assertIsNone(self.rec.action)
        self.rec.buttons(ZERO, buttons(), True)
        self.rec.buttons(ZERO, buttons(VIEW), True)
        self.assertEqual(self.rec.action, "record")

    def test_buttons(self):
        """Do not confuse Menu+A or Menu+X with recording or playback."""
        for key in (A, X):
            for keys in ((), (MENU,), (MENU, key), (key,), (), (LB,), (LB, key), ()):
                self.rec.buttons(ZERO, buttons(*keys), True)
            self.assertIsNone(self.rec.action)
        self.rec.buttons(ZERO, buttons(RB), True)
        self.rec.buttons(ZERO, buttons(RB, VIEW), True)
        self.assertEqual(self.rec.action, "play")
        self.rec.cancel()
        self.rec.buttons(ZERO, buttons(RB, VIEW), True)
        self.assertIsNone(self.rec.action)
