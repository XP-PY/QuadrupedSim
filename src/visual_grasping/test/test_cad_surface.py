"""Checks for the initial CAD partition in the ROS and FoundationPose environments."""

from dataclasses import replace
from functools import partial
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from visual_grasping.configuration import load_config
from visual_grasping.interfaces import Observation
from visual_grasping.perception.scene_obstacles import obstacle_boxes, registered_target
from visual_grasping.perception.target_tracking import TargetPose
from visual_grasping.perception.target_tracking.runtime import TrackerProcess, measure


def observation():
    """Include an invalid depth pixel and a support point between surface samples."""
    return Observation(
        np.zeros((1, 5, 3), dtype=np.uint8), np.array([[1., 0., .002, 1., 1.]]),
        np.diag([100., 100., 1.]), 20, "camera", "world", np.eye(4),
    )


class PartitionTests(unittest.TestCase):
    """Verify that the planning mask only depends on the registered surface."""

    def test_local_transform_and_pixel_order(self):
        """Query above-table samples in the original CAD frame and restore pixel order."""
        obs = observation()
        pose = TargetPose(20, "world", "mesh", np.array([
            [0., -1., 0., .03], [1., 0., 0., 0.], [0., 0., 1., 1.], [0., 0., 0., 1.],
        ]))
        query = Mock(return_value=np.array([True, True, False]))
        selected = registered_target(obs, pose, 0., .004, query)
        xyz, tolerance = query.call_args.args
        np.testing.assert_allclose(xyz[:, 1], [.03, 0., -.01], atol=1e-8)
        np.testing.assert_allclose(xyz[:, [0, 2]], 0.)
        self.assertEqual(tolerance, .004)
        np.testing.assert_array_equal(selected.image_mask, [[True, False, False, True, False]])
        np.testing.assert_array_equal(selected.mask_for_points(obs), [True, False, True, False])

    def test_mismatch_and_empty_surface(self):
        """Never use a stale mesh pose or silently reuse the initial image mask."""
        pose = TargetPose(20, "world", "mesh", np.eye(4))
        query = Mock(return_value=np.zeros(3, dtype=bool))
        for bad in (replace(pose, stamp_ns=19), replace(pose, frame="camera"),
                    replace(pose, reference="seed_camera")):
            with self.assertRaises(ValueError):
                registered_target(observation(), bad, 0., .004, query)
        query.assert_not_called()
        with self.assertRaisesRegex(RuntimeError, "No observed points"):
            registered_target(observation(), pose, 0., .004, query)

    def test_remaining_cluster_inside_envelope(self):
        """Retain a separate object inside the axis-aligned bounds of a concave target."""
        config = dict(obstacle_workspace_m=[[-.1, -.1, .004], [.1, .1, .2]],
                      obstacle_cell_m=.004, obstacle_minimum_points=3,
                      obstacle_padding_m=.004, support_z_m=0.)
        points = np.array([[.001, .001, .03], [.002, .001, .03], [.003, .001, .03]])
        args = points, np.array([0., 0., .05]), np.full(3, .1), config
        self.assertEqual(obstacle_boxes(*args), [])
        self.assertEqual(len(obstacle_boxes(*args, registered=True)), 1)

    def test_invalid_distance(self):
        """Reject nonpositive, nonfinite and nonnumerical configuration values."""
        with TemporaryDirectory() as directory:
            path = Path(directory) / "config.yaml"
            for value in ("0", "-1", ".inf", ".nan", "true", "null", "4mm"):
                path.write_text(f"preset:\n  surface_tolerance_m: {value}\n", encoding="utf-8")
                with self.assertRaisesRegex(ValueError, "surface_tolerance_m"):
                    load_config(path)

    @unittest.skipUnless(find_spec("open3d"), "Run in the FoundationPose environment.")
    def test_real_triangle_query(self):
        """Exercise the worker protocol with an open triangle, its interior and empty corners."""
        import trimesh

        mesh = trimesh.Trimesh(vertices=[[0., 0., 0.], [.1, 0., 0.], [0., .1, 0.]],
                               faces=[[0, 1, 2]], process=False)
        backend = SimpleNamespace(registration_mesh=mesh)
        tracker = TrackerProcess({"foundationpose": {"meshes": {"part": {}}}}, "part",
                                 "scene.xml", "foundationpose")
        tracker._request = partial(measure, backend)
        points = np.array([[.03, .03, .003], [.03, .03, -.003], [.03, .03, .006],
                           [.08, .08, 0.], [.5, .5, 0.]])
        np.testing.assert_array_equal(tracker.surface_mask(points, .004),
                                      [True, True, False, False, False])
        self.assertIsNone(tracker.last_status)


if __name__ == "__main__":
    unittest.main()
