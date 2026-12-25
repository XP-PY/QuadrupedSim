"""Check the byangw endpoint and ROS adaptation independently of native PCT extensions."""

from pathlib import Path
import unittest
from unittest.mock import Mock

import numpy as np
import yaml

from d1_max_slam.algorithms.pct_planner_original.backend import (
    base_poses, load_settings, plan_xyz, select_layer,
)
from d1_max_slam.global_planning import PlanRequest, planning_config

CONFIG = Path(__file__).resolve().parents[1] / "config"


class OriginalPlannerTest(unittest.TestCase):
    """Exercise original PCT settings, floor selection and output conventions."""

    def setUp(self):
        """Build two overlapping floors with one duplicate slice and no native bindings."""
        settings = load_settings(CONFIG / "algorithms/pct_planner_original.yaml")
        self.adapter = settings["adapter"]
        self.planner = Mock()
        self.planner.map_dim = [3, 2]
        self.planner.resolution = 0.1
        self.planner.astar_cost_threshold = 20
        self.planner.elev_g = np.broadcast_to(
            np.array([-0.52, -0.52, 2.98])[:, None, None], (3, 3, 2)
        ).copy()
        self.planner.trav = np.zeros_like(self.planner.elev_g)
        self.planner.trav[0] = 15
        self.planner.start_idx = np.zeros(3, dtype=int)
        self.planner.end_idx = np.zeros(3, dtype=int)
        self.planner.pos2idx.return_value = np.array([1, 2], dtype=np.float32)
        self.search = self.planner.planner.get_path_finder.return_value.get_result_matrix
        self.search.return_value = np.zeros((3, 3))
        self.request = PlanRequest((17, 0, 0.0377, 0, 0, 0, 1), (17, 0, 3.5377, 0, 0, 0, 1))

    def test_live_profile_and_settings(self):
        """Keep the two backend identifiers and parameter sets distinct."""
        path = CONFIG / "experiments/pct_planner_original.yaml"
        profile = yaml.safe_load(path.read_text())
        self.assertEqual(profile["algorithm"], "pct_planner_original")
        live = planning_config(profile, path, str(path))
        self.assertIsNone(live.start)
        self.assertIsNone(live.goal)
        with self.assertRaises(ValueError):
            load_settings(CONFIG / "algorithms/pct_planner.yaml")

    def test_manual_layer(self):
        """Honor the upstream demo's explicit zero slice where it is traversable."""
        self.assertEqual(select_layer(self.planner, self.request.start, [1, 2], 0, self.adapter), 0)
        self.assertIsNone(select_layer(self.planner, self.request.start, [1, 2], 3, self.adapter))

    def test_same_xy_different_floor(self):
        """Pass XY to upstream, set both slice indices and preserve unaligned poses."""
        path = np.array([[17.1, 0, 0.10], [17.1, 1, 0.12], [17, 0, 3.61]])
        self.planner.plan.return_value = path
        result = plan_xyz(self.planner, self.adapter, self.request)
        np.testing.assert_array_equal(result, path)
        self.assertEqual((self.planner.start_idx[0], self.planner.end_idx[0]), (1, 2))
        for point in self.planner.plan.call_args.args:
            np.testing.assert_array_equal(point, [17, 0])
        poses = base_poses(result)
        np.testing.assert_array_equal(poses[:, :3], path)
        np.testing.assert_allclose(poses[0, 5:], np.sqrt(0.5))
        np.testing.assert_allclose(poses[-1, 3:], poses[-2, 3:])

    def test_missing_floor(self):
        """Reject empty cells and over-threshold costs without snapping to a different floor."""
        for value in (50, np.nan):
            self.planner.trav[2] = value
            self.assertIsNone(plan_xyz(self.planner, self.adapter, self.request))
        self.planner.pos2idx.return_value = np.array([-1, 0])
        self.assertIsNone(plan_xyz(self.planner, self.adapter, self.request))
        self.planner.plan.assert_not_called()

    def test_guard_native_optimizer(self):
        """Keep zero- and one-step searches out of the native optimizer."""
        for steps in (0, 1):
            self.search.return_value = np.zeros((steps, 3))
            with self.assertRaisesRegex(ValueError, "two search steps"):
                plan_xyz(self.planner, self.adapter, PlanRequest(self.request.start, self.request.start))
        self.planner.plan.assert_not_called()

    def test_adjacent_xy_different_floor(self):
        """Allow a long stair route between horizontally adjacent cells on distinct floors."""
        self.planner.pos2idx.side_effect = [np.array([1, 1]), np.array([1, 2])]
        self.search.return_value = np.zeros((173, 3))
        self.planner.plan.return_value = np.array([[17.1, 0, 0.1], [17.1, 0, 3.6]])
        self.assertIsNotNone(plan_xyz(self.planner, self.adapter, self.request))
        start, goal, optimize = self.planner.planner.plan.call_args.args
        np.testing.assert_array_equal(start, [1, 1, 1])
        np.testing.assert_array_equal(goal, [2, 1, 2])
        self.assertFalse(optimize)
        self.planner.plan.assert_called_once()

    def test_no_path_during_preflight(self):
        """Stop after an unreachable nearby query without invoking the optimizer."""
        self.planner.planner.plan.return_value = False
        self.assertIsNone(plan_xyz(self.planner, self.adapter, self.request))
        self.planner.plan.assert_not_called()

    def test_no_search_result(self):
        """Report native no-path without fabricating a segment to the goal."""
        self.planner.plan.return_value = None
        self.assertIsNone(plan_xyz(self.planner, self.adapter, self.request))
