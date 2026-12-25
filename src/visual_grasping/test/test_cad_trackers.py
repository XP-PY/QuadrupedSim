"""Check CAD coordinate conventions and lost-state handling without GPU models."""

from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest

from visual_grasping.interfaces import Observation
from visual_grasping.perception.target_tracking import PoseStream
from visual_grasping.perception.target_tracking.foundationpose import FoundationPoseTracker
from visual_grasping.perception.target_tracking.m3t import M3TStream, M3TTracker
from visual_grasping.perception.target_tracking.point2pose_model import Point2PoseModelTracker, viewport
from visual_grasping.perception.target_tracking.runtime import TrackerProcess


def observation():
    """Return a translated and rotated wrist with a missing depth sample."""
    transform = np.array([[0, -1, 0, .3], [1, 0, 0, -.2], [0, 0, 1, .6], [0, 0, 0, 1]])
    return Observation(np.zeros((1, 2, 3), dtype=np.uint8), np.array([[.432, np.nan]]),
                       np.eye(3), 1, "camera", "base", transform)


@pytest.mark.parametrize("backend", ["foundationpose", "m3t", "point2pose_model"])
def test_cad_catalog_is_shared(backend):
    """Supply one CAD source to each tracker without modifying the input settings."""
    mesh = {"path": "item.stl"}
    cfg = {"foundationpose": {"meshes": {"item": mesh}, "register_iterations": 5},
           "m3t": {"view_divides": 2}, "point2pose_model": {"config": "model.yaml"}}
    worker = TrackerProcess(cfg, "item", "scene.xml", backend)
    assert worker.options["mesh"] == cfg["foundationpose"]["meshes"]["item"] == mesh
    assert "meshes" not in worker.options
    assert ("register_iterations" in worker.options) == (backend != "point2pose_model")


def test_m3t_wrist_motion_does_not_move_stationary_body():
    """Pass a world seed to M3T and transform back using the new camera extrinsics."""
    obs = observation()
    tracker = M3TTracker.__new__(M3TTracker)
    PoseStream.__init__(tracker, "mesh")
    tracker.stream = M3TStream.__new__(M3TStream)
    tracker.stream.native = Mock()
    tracker.verifier = None
    seed = np.eye(4)
    seed[2, 3] = .432
    world = obs.planning_from_camera @ seed
    with patch.object(FoundationPoseTracker, "_register", return_value=seed):
        tracker._register(obs, None)
    _, depth, camera, initial = tracker.stream.native.step.call_args.args
    np.testing.assert_allclose(camera, obs.planning_from_camera)
    np.testing.assert_array_equal(depth, [[432, 0]])
    np.testing.assert_allclose(initial, world)
    tracker.stream.native.step.return_value = world
    moved = replace(obs, planning_from_camera=np.eye(4), stamp_ns=2)
    tracker.begin(obs)
    np.testing.assert_allclose(tracker.update(moved).planning_from_reference, world)
    assert tracker.stream.native.step.call_args.args[-1] is None


def test_point2pose_rejects_held_pose_and_restores_cad_origin():
    """Never plan against an unregistered identity or a held pose from a lost frame."""
    obs = observation()
    tracker = Point2PoseModelTracker.__new__(Point2PoseModelTracker)
    PoseStream.__init__(tracker, "mesh")
    tracker.begin(obs)
    tracker.index = 1
    tracker.crop_size = 0
    tracker.intrinsics = obs.intrinsics
    tracker.centered_from_mesh = np.eye(4)
    tracker.centered_from_mesh[:3, 3] = [-.01, .02, 0]
    obj = SimpleNamespace(lost=True, pose=np.eye(4))
    tracker.pipeline = Mock(objects=[obj])
    frame_module = SimpleNamespace(Frame=SimpleNamespace)
    with patch.dict("sys.modules", {"point2pose.data_types.frame": frame_module}):
        assert tracker.update(replace(obs, stamp_ns=2)) is None
        assert tracker.last_status.state == "lost"
        obj.lost = False
        pose = tracker.update(replace(obs, stamp_ns=3))
    assert tracker.last_status.state == "recovered"
    assert pose.reference == "mesh"
    np.testing.assert_allclose(pose.planning_from_reference, obs.planning_from_camera @ tracker.centered_from_mesh)


def test_point2pose_square_viewport_preserves_rays():
    """Check a right-edge crop with a principal point outside the new viewport."""
    mask = np.zeros((400, 640), dtype=bool)
    mask[120:160, 590:640] = True
    k = np.array([[300., 0, 320], [0, 300., 200], [0, 0, 1.]])
    (rows, cols), new = viewport(mask, k, 224, 512)
    assert mask[rows, cols].sum() == mask.sum()
    assert mask[rows, cols].shape == (224, 224)
    pixel = np.array([610, 140, 1.])
    projected = new @ np.linalg.solve(k, pixel)
    np.testing.assert_allclose(projected[:2], (pixel[:2] - [cols.start, rows.start]) * 512 / 224)
