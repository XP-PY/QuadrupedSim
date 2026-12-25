"""Check D1 inputs and result handling without replacing PCT search in production."""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock

import numpy as np
import yaml

from d1_max_slam.algorithms.pct_planner.backend import load_settings, plan_xyz
from d1_max_slam.global_planning import PlanRequest, planning_config


CONFIG = Path(__file__).resolve().parents[1] / "config"
PARAMETERS = CONFIG / "algorithms/pct_planner.yaml"


class PctPlannerTest(unittest.TestCase):
    """Check the adapter against the TRON2 wrapper's public inputs and outputs."""

    def setUp(self):
        """Set up a manual cross-floor query with different start and goal heights."""
        self.navigation = load_settings(PARAMETERS)["navigation"]
        self.request = PlanRequest((5, 5, 0.5, 0, 0, 0, 1), (-6, -1, 5, 0, 0, 0, 1))
        self.backend = Mock()
        self.backend.selectLayer.side_effect = [0, 3]
        self.backend.pos2idx.side_effect = [np.array([4, 7]), np.array([1, 2])]
        self.backend.plan.return_value = np.array([[4.9, 5, 0.4], [0, 2, 2.4], [-6, -1, 4.9]])

    def test_profiles(self):
        """Validate fixed Building inputs and live pose topics against the common API."""
        for scenario in ("pct_planner", "pct_planner_building"):
            path = CONFIG / f"experiments/{scenario}.yaml"
            profile = yaml.safe_load(path.read_text())
            self.assertEqual(profile["algorithm"], "pct_planner")
            config = planning_config(profile, path, str(path))
            if scenario == "pct_planner":
                self.assertIsNone(config.start)
                self.assertIsNone(config.goal)
            else:
                self.assertEqual((config.start, config.goal), (self.request.start, self.request.goal))

    def test_invalid_settings(self):
        """Catch unknown keys, invalid layer overrides and non-finite thresholds."""
        with TemporaryDirectory() as tmp:
            file = Path(tmp) / "settings.yaml"
            for key, value in (("goal_layer", -2), ("start_layer", True), ("keep_goal_on_start_layer", 0),
                               ("align_path_z_to_pose", "false"), ("typo", 0), ("max_path_z_alignment", np.inf)):
                settings = load_settings(PARAMETERS)
                settings["navigation"][key] = value
                file.write_text(yaml.safe_dump(settings))
                with self.subTest(key=key), self.assertRaises(ValueError):
                    load_settings(file)

    def test_automatic_layers_and_alignment(self):
        """Preserve native intermediate XY and relative elevations with a common Z shift."""
        result = plan_xyz(self.backend, self.navigation, self.request)
        np.testing.assert_allclose(result, [[5, 5, 0.5], [0, 2, 2.5], [-6, -1, 5]])
        self.assertEqual(self.backend.plan.call_args.kwargs, {
            "start_layer": None, "end_layer": None, "keep_goal_on_start_layer": False,
        })
        for xyz, pose in zip(self.backend.plan.call_args.args, (self.request.start, self.request.goal)):
            np.testing.assert_array_equal(xyz, pose[:3])

    def test_same_xy_different_layers(self):
        """Allow vertically overlapping floors and preserve explicit layer indices."""
        self.navigation.update(start_layer=0, goal_layer=3, align_path_z_to_pose=False)
        self.backend.pos2idx.side_effect = [np.array([4, 7]), np.array([4, 7])]
        request = PlanRequest(self.request.start, (5, 5, 5, 0, 0, 0, 1))
        self.backend.plan.return_value[-1, :2] = [5, 5]
        result = plan_xyz(self.backend, self.navigation, request)
        self.assertAlmostEqual(result[-1, 2], 4.9)
        self.assertEqual(self.backend.plan.call_args.kwargs["end_layer"], 3)

    def test_short_query(self):
        """Never pass an empty or one-point search result to the native optimizer."""
        for end, layer in (([4, 7], 3), ([5, 7], 3), ([5, 8], 4)):
            self.backend.selectLayer.side_effect = [3, layer]
            self.backend.pos2idx.side_effect = [np.array([4, 7]), np.array(end)]
            with self.subTest(end=end, layer=layer), self.assertRaisesRegex(ValueError, "two search steps"):
                plan_xyz(self.backend, self.navigation, self.request)
        self.backend.plan.assert_not_called()

    def test_keep_layer_fallback(self):
        """Let upstream retry automatic selection when the start slice is blocked."""
        self.navigation["keep_goal_on_start_layer"] = True
        self.backend.selectLayer.side_effect = [0, ValueError("Blocked"), 3]
        result = plan_xyz(self.backend, self.navigation, self.request)
        self.assertEqual(result[-1, 2], 5.0)
        self.assertTrue(self.backend.plan.call_args.kwargs["keep_goal_on_start_layer"])
        self.assertIsNone(self.backend.plan.call_args.kwargs["end_layer"])

    def test_no_path(self):
        """Keep an upstream failed search distinct from malformed output."""
        self.backend.plan.return_value = None
        self.assertIsNone(plan_xyz(self.backend, self.navigation, self.request))
        self.backend.pos2idx.side_effect = ValueError("Outside map")
        self.assertIsNone(plan_xyz(self.backend, self.navigation, self.request))

    def test_unsafe_alignment(self):
        """Reject an offset above the TRON2 alignment limit."""
        self.backend.plan.return_value[0, 2] = -4
        with self.assertRaisesRegex(ValueError, "alignment"):
            plan_xyz(self.backend, self.navigation, self.request)

    def test_bad_output(self):
        """Reject NaN and keep the native map coordinates intact."""
        self.backend.plan.return_value[1, 0] = np.nan
        with self.assertRaisesRegex(ValueError, "malformed"):
            plan_xyz(self.backend, self.navigation, self.request)
