"""Check 3D local planning contracts and SCAN curve conversion without ROS."""

from dataclasses import replace
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np
import yaml

from d1_max_slam.algorithms.scan_planner.backend import (
    native_parameters, native_runtime, reference_spacing, reference_waypoints, sample_spline, thin_reference,
)
from d1_max_slam.local_planning import LocalSession, Trajectory, fresh, local_config


ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT / "config/experiments/scan_planner.yaml"
PARAMS = ROOT / "config/algorithms/scan_planner.yaml"
START = (0.0, 0.0, 0.54424959, 0.0, 0.0, 0.0, 1.0)
GOAL = (0.0, 0.0, 3.54424959, 0.0, 0.0, 1.0, 0.0)
NOW = 5_000_000_000


class LocalPlanningTest(unittest.TestCase):
    """Check the public gate independently from the selected native algorithm."""

    def setUp(self):
        """Prepare a ready session whose endpoints overlap in XY on different floors."""
        self.profile = yaml.safe_load(PROFILE.read_text(encoding="utf-8"))
        self.config = local_config(self.profile, PROFILE)
        session = self.session = LocalSession(self.config)
        session.set_tracking("tracking")
        session.pose, session.pose_ns = START, NOW
        session.cloud_ns = NOW
        session.set_route("map", (START, GOAL))
        session.set_global_status("succeeded")

    def test_config(self):
        """Reject malformed clocks, frame aliases, unsupported sources and invalid limits."""
        for change in ({"task": "mapping"}, {"map_frame": "base_link"}, {"use_sim_time": "false"},
                       {"pose_max_age_s": -1}, {"cloud_max_age_s": float("nan")}, {"sample_period_s": 0},
                       {"lidar_extrinsics": ""}, {"cloud_source": "dual"}, {"planning_timeout_s": True}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                local_config({**self.profile, **change}, PROFILE)

    def test_gate(self):
        """Require valid measurements, a successful status and a nonempty route."""
        session = self.session
        self.assertIsNone(session.gate(NOW))
        session.pose = GOAL
        self.assertEqual(session.gate(NOW), "reached")
        session.pose = START
        session.cloud_ns = NOW - 500_000_001
        self.assertEqual(session.gate(NOW), "waiting_for_cloud")
        session.cloud_ns = NOW
        session.set_global_status("planning")
        session.set_global_status("succeeded")
        self.assertEqual(session.gate(NOW), "waiting_for_path")
        session.set_route("map", (START, GOAL))
        self.assertIsNone(session.gate(NOW))
        session.set_route("map", ())
        self.assertEqual(session.gate(NOW), "waiting_for_path")

    def test_bad_route_withdraws(self):
        """An invalid replacement must not preserve an earlier valid route."""
        for frame, pose in (("odom", GOAL), ("map", (float("nan"), *GOAL[1:])), ("map", GOAL[:3])):
            self.session.set_route("map", (START, GOAL))
            with self.assertRaises(ValueError):
                self.session.set_route(frame, [pose])
            self.assertEqual(self.session.gate(NOW), "waiting_for_path")

    def test_tracking_and_time(self):
        """Old scans and poses cannot reactivate a route after tracking loss."""
        self.assertEqual(self.session.gate(NOW - 1), "waiting_for_localization")
        self.assertEqual(self.session.gate(NOW + 500_000_001), "waiting_for_localization")
        self.assertFalse(fresh(0, 1, 1.0))
        self.session.set_tracking("lost")
        self.session.set_tracking("tracking")
        self.assertEqual(self.session.gate(NOW), "waiting_for_localization")
        self.assertIsNone(self.session.cloud_ns)
        self.assertFalse(self.session.route)

    def test_native_contract(self):
        """Preserve PCT body heights and switch point coordinates with the selected source."""
        for source in ("front", "registered"):
            params = native_parameters(PARAMS, replace(self.config, cloud_source=source))
            self.assertEqual(params["grid_map.cloud_is_world"], source == "registered")
            self.assertFalse(params["grid_map.need_extrinsic"])
            self.assertEqual(params["grid_map.body_height"], 0.0)
            self.assertEqual(params["fsm.navi_mode"], 3)
            self.assertTrue(params["use_sim_time"])
        route = [START, START, GOAL, GOAL, START]
        self.assertEqual(list(reference_waypoints(route, START)), [GOAL, START])

    def test_tron2_contract(self):
        """Keep TRON2 start checks and reject configuration from the other backend."""
        path = PARAMS.with_name("scan_planner_tron2.yaml")
        params = native_parameters(path, self.config, "scan_planner_tron2")
        self.assertTrue(params["fsm.require_reference_path_start_near_odom"])
        self.assertEqual(params["fsm.reference_path_start_tolerance"], 0.5)
        self.assertTrue(params["fsm.align_reference_path_z_to_odom"])
        self.assertEqual(params["fsm.reference_path_topic"], "initial_path")
        self.assertEqual(params["fsm.goal_status_topic"], "local_goal_status")
        for file, algorithm in ((path, "scan_planner"), (PARAMS, "scan_planner_tron2")):
            with self.assertRaises(ValueError):
                native_parameters(file, self.config, algorithm)

    def test_reference_spacing(self):
        """Accept positive spacing only in the community adapter and keep it out of ROS."""
        self.assertEqual(reference_spacing(PARAMS, "scan_planner"), 0.0)
        self.assertNotIn("adapter", native_parameters(PARAMS, self.config))
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "settings.yaml"
            for value in ("-0.1", ".nan", ".inf", "true", "null", "abc"):
                path.write_text(f"adapter: {{reference_spacing_m: {value}}}")
                with self.assertRaises(ValueError):
                    reference_spacing(path, "scan_planner")
            path.write_text("adapter: {reference_spacing_m: 0.3}")
            self.assertEqual(reference_spacing(path, "scan_planner"), 0.3)
            with self.assertRaises(ValueError):
                reference_spacing(path, "scan_planner_tron2")

    def test_thin_reference(self):
        """Keep original endpoints, switchbacks and altitude changes on coarse sampling."""
        route = tuple((i / 10, *START[1:]) for i in range(11))
        self.assertEqual(thin_reference(route, 0.0), route)
        self.assertEqual(thin_reference(route, 0.5), (route[0], route[5], route[10]))
        self.assertEqual(thin_reference(route[:2], 2.0), route[:2])
        self.assertEqual(thin_reference((START,) * 4, 0.5), (START,) * 4)
        turn = (*route, *route[-2::-1])
        self.assertEqual(thin_reference(turn, 5.0), (route[0], route[-1], route[0]))
        peak = (route[0], (0.5, 0.0, START[2] + 0.04, *START[3:]), route[-1])
        self.assertEqual(thin_reference(peak, 5.0), peak)
        sparse = thin_reference(route, 0.5)
        self.assertEqual(tuple(reference_waypoints(sparse, START)), sparse[1:])

    def test_separate_binaries(self):
        """Fail closed when the selected installation is absent despite the other overlay."""
        with TemporaryDirectory() as tmp, patch.dict(os.environ, D1_SLAM_WS=tmp, LD_LIBRARY_PATH="/underlay"):
            relative = Path("lib/scan_planner/scan_planner_node")
            community = Path(tmp) / "scan_planner/install/scan_planner" / relative
            prefix = Path(tmp) / "scan_planner_tron2/install"
            for path in (community, prefix / relative):
                path.parent.mkdir(parents=True)
                path.touch(mode=0o755)
                if path == community:
                    with self.assertRaises(FileNotFoundError):
                        native_runtime("scan_planner_tron2")
            executable, env = native_runtime("scan_planner_tron2")
            self.assertEqual(executable, prefix / relative)
            self.assertEqual(env["LD_LIBRARY_PATH"], f"{prefix}/lib:/underlay")
            self.assertEqual(native_runtime("scan_planner")[0], community)
            self.assertEqual(os.environ["LD_LIBRARY_PATH"], "/underlay")

    def test_native_knot_span(self):
        """Respect nonzero knot origin, exact duration, 3D coordinates and tangent yaw."""
        controls = [[0, i, i / 4] for i in range(5)]
        curve = sample_spline(NOW, 3, np.arange(1, 10), controls, 0.3)
        self.assertEqual(curve.offsets_ns[-1], 2_000_000_000)
        self.assertTrue(curve.valid_at(NOW))
        self.assertFalse(curve.valid_at(NOW - 1))
        self.assertFalse(curve.valid_at(NOW + curve.offsets_ns[-1]))
        np.testing.assert_allclose(curve.poses[0][:3], [0, 1, 0.25])
        np.testing.assert_allclose(curve.poses[-1][:3], [0, 3, 0.75])
        np.testing.assert_allclose(curve.poses[0][3:], [0, 0, np.sqrt(0.5), np.sqrt(0.5)])

    def test_stop_and_invalid_curves(self):
        """A stationary stop cannot be published as a new moving trajectory."""
        controls = [START[:3]] * 6
        self.assertIsNone(sample_spline(NOW, 3, np.arange(10), controls, 0.05))
        for knots in (np.arange(9), np.zeros(10), [float("nan")] * 10):
            with self.assertRaises(ValueError):
                sample_spline(NOW, 3, knots, controls, 0.05)
        with self.assertRaises(ValueError):
            Trajectory(NOW, (0, 0), (START, GOAL))
