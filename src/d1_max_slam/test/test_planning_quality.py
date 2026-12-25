"""Regression tests for offline geometric PCT and SCAN comparisons."""

from importlib.util import find_spec
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[3]
HAS_MUJOCO = find_spec("mujoco") is not None
if HAS_MUJOCO:
    import mujoco

    with patch.object(sys, "path", [str(ROOT / "scripts/d1_max_slam"), *sys.path]):
        from score_planning_quality import aggregate, pct_timings, scan_timings, score_query
        from stairwell_geometry import Polyline, Stairwell, global_checks, match_interval, project, shape_metrics
        from stairwell_planning import SCENE, collision_scene


def curve(*points):
    """Create a recorded path with an identity XYZW quaternion at every point."""
    return Polyline([(*p, 0, 0, 0, 1) for p in points])


@unittest.skipUnless(HAS_MUJOCO, "Requires MuJoCo")
class MatchingTest(unittest.TestCase):
    """Check common arc selection independently of the robot and scene files."""

    def test_native_shape(self):
        """Keep original path length, both cut boundaries and SLERP at interior samples."""
        path = Polyline([[0, 0, 0, 0, 0, 0, 1], [0, 0, 0, 0, 0, 0, 1], [2, 0, 0, 0, 0, 1, 0]])
        s, xyz, q = path.sample(.25, 1.75, step=.25)
        np.testing.assert_allclose(s[[0, -1]], [.25, 1.75])
        np.testing.assert_allclose(q[3], [0, 0, 2 ** -.5, 2 ** -.5])
        self.assertEqual(shape_metrics(xyz, s)["mean_curvature"], 0)
        corner = curve((0, 0, 0), (1, 0, 0), (1, 0, 1))
        scores = shape_metrics(corner.xyz, corner.s)
        self.assertAlmostEqual(scores["mean_curvature"], np.pi / 4)
        self.assertEqual(scores["max_slope_deg"], 90)
        with self.assertRaises(ValueError):
            curve((0, 0, 0), (0, 0, 0))
        with self.assertRaises(ValueError):
            Polyline([[0] * 7, [1] * 7])

    def test_same_floor_segment(self):
        """Project onto the correct level and clip unequal previews to common XYZ progress."""
        pct = curve((0, 0, 0), (4, 0, 0), (4, 0, 3), (0, 0, 3))
        a = project(pct, curve((3.5, .1, 3), (.5, .1, 3)))
        b = project(pct, curve((3, 0, 3), (1, 0, 3)))
        bounds, issues = match_interval({"a": a, "b": b})
        self.assertEqual(issues, [])
        np.testing.assert_allclose(bounds["pct"], [8, 10])
        np.testing.assert_allclose(bounds["a"], [.5, 2.5])
        np.testing.assert_allclose(bounds["b"], [0, 2])

    def test_unmatched_previews(self):
        """Reject far endpoints, folds, short intersections and cross-flight shortcuts."""
        pct = curve((0, 0, 0), (4, 0, 0), (4, 0, 3), (0, 0, 3))
        for points, issue in [([(0, 0, 0), (2, 0, 0), (1.5, 0, 0)], "a:retreat"),
                              ([(0, 0, 0), (0, 0, 3)], "a:jump"),
                              ([(0, 0, 1.5), (2, 0, 1.5)], "a:jump"),
                              ([(0, .51, 0), (2, .51, 0)], "a:offset"),
                              ([(2, 0, 0), (0, 0, 0)], "a:backwards")]:
            bounds, reasons = match_interval({"a": project(pct, curve(*points))})
            self.assertFalse(bounds)
            self.assertIn(issue, reasons)
        _, reasons = match_interval({"a": project(pct, curve((0, 0, 0), (2, 0, 0))),
                                     "b": project(pct, curve((1.5, 0, 0), (3, 0, 0)))})
        self.assertEqual(reasons, ["short_common"])

    def test_global_constraints(self):
        """Require valid endpoints and the expected landing even on continuous clear paths."""
        p = curve((1, 0, 0), (1, 0, 3.5))
        req = dict(start=[1, 0, 0], goal=[1, 0, 3.5])
        scores = dict(start_rank=11, end_rank=22, continuous=True, supported=True, base_hit=False)
        self.assertTrue(global_checks("turn12", req, p, scores)["global_pass"])
        self.assertFalse(global_checks("up12a", req, p, scores)["connected"])
        req["start"][2] = .251
        self.assertFalse(global_checks("turn12", req, p, scores)["global_pass"])

    def test_timing_log_alignment(self):
        """Sum repeated A* calls and omit ambiguous SCAN matches, including ANSI logs."""
        block = ("Diagonal heuristic is used\npath found, time elapsed: 1.1 ms\n"
                 "path found, time elapsed: 2.3 ms\nfloor12 18.1 succeeded\n"
                 "Optimization finished for N = 2, time elapsed: 3.2 ms")
        times = pct_timings(block + block.replace("floor12 18.1 succeeded", "offline"))
        self.assertAlmostEqual(times["floor12"]["search_ms"], 3.4)
        self.assertAlmostEqual(times["floor12"]["optimize_ms"], 3.2)
        cases = {"x": dict(start_s=2, stop_s=4, curves=[{}])}
        scan = ("Dispatching SCAN route at 2.1s on /x\n"
                "total time:\x1b[42m0.0005\x1b[0m,optimize:0.00045,refine:5e-05\n")
        self.assertEqual(scan_timings(scan, cases)["x"]["total_ms"], .5)
        self.assertFalse(scan_timings(scan + scan, cases))
        self.assertFalse(scan_timings(scan.replace("2.1s", "4.0s"), cases))


@unittest.skipUnless(HAS_MUJOCO and (SCENE / "scene.xml").exists() and
                     (ROOT / "sim/robots/d1_max/robot.xml").exists(), "Requires generated stairwell and D1")
class GeometryTest(unittest.TestCase):
    """Check measured geometry against known tread locations and unpruned scene distances."""

    @classmethod
    def setUpClass(cls):
        """Build one collision scene in the historical map frame for all tests."""
        cls.scene = Stairwell(*collision_scene(recorded_height=.555648258579))

    def test_support(self):
        """Distinguish stacked treads, inside-solid points, air over a divider and real gaps."""
        world = np.array([[9.64, -1.15, .8], [9.64, -1.15, 4.3], [9.64, -1.15, 3.65],
                          [10, 0, 3.65], [13.35, 0, 5.8], [50, 0, 1]])
        rank, top = self.scene.support(world)
        np.testing.assert_array_equal(rank, [1, 23, 23, 0, 33, -1])
        np.testing.assert_allclose(top[:5], [.17, 3.67, 3.67, 0, 5.25])
        self.assertTrue(np.isnan(top[-1]))

    def test_body_distances(self):
        """Validate wall penetration and compare pruned clearance to all obstacle pairs."""
        scene = self.scene
        for xyz, yaw in [([-8.25, 0, scene.height], 0), ([10.3, -1.05, 1.2], .6), ([13, 0, 5.7], 1.2)]:
            _, _, gap = scene.clearance(xyz, Rotation.from_euler("z", yaw).as_quat())
            distances = [mujoco.mj_geomDistance(scene.model, scene.data, scene.body, geom, 100, None)
                         for i, geom in enumerate(scene.ids) if not scene.terrain[i] or scene.bottom[i] > xyz[2]]
            self.assertAlmostEqual(gap, max(0, min(distances)), places=6)
        quat = np.array([0, 0, 0, 1.])
        terrain, wall, gap = scene.clearance([-8.25, 1.1, scene.height], quat)
        self.assertEqual(terrain, 0)
        self.assertGreater(wall, .02)
        self.assertEqual(gap, 0)
        ground, _, gap = scene.clearance([-8.25, 0, .04], quat)
        self.assertGreater(ground, 0)
        self.assertGreater(gap, 1)

    def test_missing_preview(self):
        """Preserve denominators and the available paired comparison if a planner fails."""
        a = np.array([-8.25, 0, self.scene.height]) - self.scene.origin
        p = curve(a, a + [1.2, 0, 0])
        case = score_query(self.scene, "test", ["a", "b"], .05, "floor12", "floor",
                           dict(status="succeeded", start=a, goal=p.xyz[-1]), {"pct": p, "a": p}, {"a": {}})
        out = aggregate([case], "common", ["pct", "a", "b"])
        self.assertEqual(out["complete"], 0)
        self.assertEqual(out["issues"]["b:missing"], 1)
        pair = aggregate([case], "pair_a", ["pct", "a"])
        self.assertEqual(pair["complete"], 1)
        self.assertEqual(pair["planners"]["a"]["paired"]["geometric_pass"]["tied"], 1)
        self.assertEqual(pair["planners"]["pct"]["counts"]["geometric_pass"], 1)
