"""Check CAD symmetry detection and its separation from initial registration."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from visual_grasping.perception.target_tracking import TargetPose
from visual_grasping.perception.target_tracking.runtime import measure
from visual_grasping.perception.target_tracking.symmetry import equivalent_pose, preset_reference


@pytest.mark.parametrize("eligible", [True, False])
def test_automatic_tracking_keeps_measured_seed(eligible):
    """Keep the initial yaw and suppress later spin only for acceptable geometry."""
    config = dict(control_strategy="ik_interp_mpc", ik_interp_mpc=dict(auto_axial_tracking=True),
                  preset={})
    worker = Mock()
    worker.axial_surface_check.return_value = {"eligible": eligible}
    initial = np.eye(4)
    initial[:3, :3] = Rotation.from_euler("zy", [63., 13.], degrees=True).as_matrix()
    initial[:3, 3] = [.5, .1, .2]
    raw = TargetPose(1, "base", "mesh", initial)
    seed, mode, check = preset_reference(config, "unknown", worker, raw, .003)
    worker.axial_surface_check.assert_called_once_with(.003)
    assert seed is raw and check["eligible"] is eligible
    moved = initial.copy()
    moved[:3, 3] += [.004, -.002, .001]
    tilt = Rotation.from_euler("x", 6., degrees=True).as_matrix()
    spin = Rotation.from_euler("z", 165., degrees=True).as_matrix()
    moved[:3, :3] = initial[:3, :3] @ tilt @ spin
    estimate = TargetPose(2, "base", "mesh", moved.copy())
    corrected = equivalent_pose(estimate, mode, seed).planning_from_reference
    expected = moved.copy()
    if eligible:
        expected[:3, :3] = initial[:3, :3] @ tilt
    np.testing.assert_allclose(corrected, expected, atol=1e-12)
    np.testing.assert_array_equal(estimate.planning_from_reference, moved)


@pytest.mark.parametrize("strategy,options,catalog,mode", [
    ("ik_interp_mpc", {"auto_axial_tracking": True}, {"part": None}, None),
    ("ik_interp_mpc", {"auto_axial_tracking": True}, {"part": "cube"}, "cube"),
    ("ik_interp_mpc", {"auto_axial_tracking": False}, {"part": "axial"}, "axial"),
    ("ik_interp_mpc", {}, {}, None),
    ("ik_interp_mpc", {"auto_axial_tracking": False}, {}, None),
    ("mpc", {"auto_axial_tracking": True}, {}, None),
])
def test_automatic_tracking_respects_existing_policies(strategy, options, catalog, mode):
    """Skip the worker query for explicit policies, old settings and other strategies."""
    config = dict(control_strategy=strategy, ik_interp_mpc=options, preset=dict(symmetry=catalog))
    worker = Mock()
    raw = TargetPose(1, "base", "mesh", np.eye(4))
    _, actual, check = preset_reference(config, "part", worker, raw, .003)
    assert actual == mode and check is None
    worker.axial_surface_check.assert_not_called()


def test_surface_query_in_tracker_environment():
    """Accept a centered circular CAD and reject an offset cylinder and a square prism."""
    pytest.importorskip("open3d")
    import trimesh

    mesh = trimesh.creation.cylinder(radius=.025, height=.1, sections=64)
    packet = {"axial_tolerance_m": .003}
    tracker = SimpleNamespace(registration_mesh=mesh)
    assert measure(tracker, packet)["eligible"]
    mesh.apply_translation([.004, 0., 0.])
    assert not measure(tracker, packet)["eligible"]
    tracker.registration_mesh = trimesh.creation.box(extents=[.05, .05, .1])
    assert not measure(tracker, packet)["eligible"]
