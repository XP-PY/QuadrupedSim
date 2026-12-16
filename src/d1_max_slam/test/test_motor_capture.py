"""Check read-only motor trial diagnostics without a ROS installation or a robot."""

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from types import SimpleNamespace
import unittest


SCRIPT = Path(__file__).resolve().parents[3] / "scripts/d1_max_slam/inspect_motor_bag.py"
SPEC = spec_from_file_location("inspect_motor_bag", SCRIPT)
capture = module_from_spec(SPEC)
SPEC.loader.exec_module(capture)
NAMES = [leg + joint for leg in ("fl", "fr", "bl", "br")
         for joint in ("1_hip_roll", "2_hip_pitch", "3_knee_pitch", "4_foot")]


def sample(names, stamp, delta=0.0):
    """Build a name-dependent message whose order can be changed independently."""
    position = [NAMES.index(name) + delta for name in names]
    velocity = [delta if "foot" in name else 0.0 for name in names]
    header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=stamp))
    return SimpleNamespace(header=header, name=names, position=position, velocity=velocity, effort=[])


class MotorInspectionTest(unittest.TestCase):
    """Exercise per-name coverage, time diagnostics and operator annotations."""

    def test_order_changes_and_empty_effort(self):
        """A permutation must not be confused with movement or with missing names."""
        first, second = capture.JointStream(), capture.JointStream()
        for i, names in enumerate((NAMES, NAMES[::-1])):
            first.add(sample(names, 100 + i), 100 + i)
            second.add(sample(NAMES[::-1], 100 + i), 100 + i)
        result = capture.compare(first, second, 100)
        self.assertTrue(result["axes_match_16"])
        self.assertEqual(result["varying_axes"], [])
        self.assertEqual(result["usable_for"], "feedback_only")
        self.assertEqual(first.errors["effort_empty"], 2)
        self.assertNotIn("effort", first.values[NAMES[0]])
        self.assertEqual(first.errors["changed_order"], 1)

    def test_anomalies(self):
        """Report missing axes, inconsistent arrays, jumps and non-finite values."""
        stream = capture.JointStream()
        stream.add(sample(NAMES, 1), 11)
        bad = sample(NAMES, 2)
        bad.position[3] += 6.0
        bad.position[0] = float("nan")
        bad.velocity.pop()
        stream.add(bad, 12)
        self.assertEqual(stream.errors["wheel_jump:fl4_foot"], 1)
        stream.add(sample(NAMES[:-1], 3), 13)
        self.assertEqual(stream.errors["wheel_jump:fl4_foot"], 2)
        self.assertEqual(stream.errors["position_nonfinite"], 1)
        self.assertEqual(stream.errors["velocity_length"], 1)
        self.assertFalse(capture.compare(stream, stream, 11)["axes_match_16"])

    def test_timing_and_missing_echo(self):
        """Keep invalid header stamps distinct from good recorder times."""
        state = capture.JointStream()
        for index, stamp in enumerate((0, 5, 5, 4)):
            state.add(sample(NAMES, stamp), 100 + index * 5_000_000)
        report = state.report()
        self.assertEqual(report["hz"], 200)
        self.assertEqual(report["p95_ms"], 5.0)
        for key in ("zero", "repeated", "backwards"):
            self.assertEqual(report["header"][key], 1)
            self.assertEqual(report[key], 0)
        self.assertEqual(capture.compare(capture.JointStream(), state, 100)["usable_for"], "feedback_only")

    def test_manual_segments(self):
        """Clip labels to the actual bag and check variation for jointly observed axes."""
        origin = 1_790_000_000_000_000_000
        marks = [{"action": "rest", "time_ns": origin - 1000},
                 {"action": "forward", "time_ns": origin + 500_000_000}]
        intervals = capture.segments(marks, origin, origin + capture.NS)
        self.assertEqual(intervals[0]["start_s"], 0)
        self.assertEqual(intervals[1]["start_s"], 0.5)
        self.assertEqual(intervals[1]["end_s"], 1)
        check = capture.SegmentCheck()
        for i in (0, 1):
            check.add(capture.ECHO, sample(NAMES, i, i), origin + 100 * i)
            check.add(capture.STATE, sample(NAMES[::-1], i, i), origin + 100 * i + 10)
        self.assertEqual(check.report()["overlap_s"], 90 / capture.NS)
        self.assertEqual(set(check.report()["varying_axes"]), set(NAMES))
