"""Check the FoundationPose mask policy without importing the GPU networks."""

from dataclasses import replace
from unittest.mock import Mock

import numpy as np
import pytest

from visual_grasping.interfaces import Observation
from visual_grasping.perception.target_tracking import PoseStream
from visual_grasping.perception.target_tracking.foundationpose import FoundationPoseTracker


def seeded_tracker(log_only, tracker_type=FoundationPoseTracker):
    """Start a CPU-only stream with one reliable pose and a mock verifier."""
    obs = Observation(np.zeros((2, 2, 3), dtype=np.uint8), np.ones((2, 2)),
                      np.eye(3), 1, "camera", "base", np.eye(4))
    tracker = tracker_type.__new__(tracker_type)
    PoseStream.__init__(tracker, "mesh")
    tracker.begin(obs)
    tracker.estimator = Mock()
    tracker.log_only = log_only
    tracker._refine = Mock(return_value=np.eye(4))
    tracker._register = Mock(return_value=np.eye(4))
    tracker.verifier = Mock(min_pixels=4, min_iou=0.4, retry_after=0, retry_ns=10)
    tracker.verifier.observe.return_value = np.ones((2, 2), dtype=bool)
    tracker.verifier.lost.side_effect = [False, True, False]
    tracker.verifier.overlap.side_effect = [0.2, 0.1, 0.9]
    return tracker, obs


@pytest.mark.parametrize("empty", [False, True])
def test_log_only_continues_after_persistent_mismatch(empty):
    """Keep every refinement even when the mask disappears or has poor overlap."""
    tracker, obs = seeded_tracker(True)
    if empty:
        tracker.verifier.observe.return_value[:] = False
        tracker.verifier.overlap.side_effect = [0., 0., 0.9]
    for i, verdict in enumerate(("suspect", "lost", "match"), start=2):
        if i == 4:
            tracker.verifier.observe.return_value[:] = True
        pose = tracker.update(replace(obs, stamp_ns=i))
        assert pose.stamp_ns == i
        assert tracker.last_status.state == "tracking"
        assert tracker.last_status.mask_check == verdict
        assert tracker.last_status.valid_mask_pixels == (0 if empty and i < 4 else 4)
        assert not tracker.last_status.registration_attempted
    assert tracker._refine.call_count == tracker.verifier.observe.call_count == 3
    assert tracker.verifier.lost.call_args_list[-1].args == (4, True)
    tracker._register.assert_not_called()


def test_enforced_mismatch_still_withholds_and_registers():
    """Preserve the original recovery policy outside the ablation."""
    tracker, obs = seeded_tracker(False)
    assert tracker.update(replace(obs, stamp_ns=2)) is None
    assert tracker.last_status.state == "suspect"
    assert tracker.update(replace(obs, stamp_ns=3)).stamp_ns == 3
    assert tracker.last_status.state == "recovered"
    assert tracker.last_status.registration_attempted
    tracker._register.assert_called_once()


def test_raw_spin_is_distinct_from_axial_control(tmp_path, monkeypatch):
    """Separate M3T spin from the TCP motion on an axially symmetric object."""
    import json
    from pathlib import Path

    monkeypatch.syspath_prepend(str(Path("scripts/visual_grasping").resolve()))
    from compare_mask_checks import frame_errors

    identity = np.eye(4).tolist()
    raw = np.eye(4)
    raw[:2, :2] = [[0, -1], [1, 0]]
    samples = [
        dict(stamp_ns=10, motion_from_seed=identity, raw_planning_from_object=raw.tolist(), mask_check="lost"),
        dict(stamp_ns=20, stale=True, mask_check="lost"),
    ]
    task = dict(capture_ns=1, preset=dict(symmetry="axial", planning_from_object=identity,
                                         raw_planning_from_object=identity),
                tracking=dict(seed_stamp_ns=1, seed_tcp=identity, samples=samples))
    (tmp_path / "evaluation.json").write_text(json.dumps({"task": task}), encoding="utf-8")
    np.savez(tmp_path / "reference.npz", item=[[0, 0, 0, 0, 1, 0, 0, 0]])
    tracked, stale = frame_errors(tmp_path, "item")
    assert tracked["raw_drift_deg"] == pytest.approx(90)
    assert tracked["tcp_deg"] == tracked["drift_deg"] == 0
    assert "tcp_mm" not in stale and "raw_drift_mm" not in stale


def test_m3t_log_only_keeps_updating_without_reset():
    """Report SAM loss while retaining the M3T pose and the original registration."""
    from visual_grasping.perception.target_tracking.m3t import M3TTracker

    tracker, obs = seeded_tracker(True, M3TTracker)
    tracker.verifier.observe.return_value[:] = False
    tracker._refine.side_effect = [np.eye(4), np.eye(4)]
    for stamp in (2, 3):
        pose = tracker.update(replace(obs, stamp_ns=stamp))
        assert pose.stamp_ns == stamp
    assert tracker.last_status.mask_check == "lost"
    assert tracker.last_status.state == "tracking"
    assert tracker._refine.call_count == 2
    tracker._register.assert_not_called()
