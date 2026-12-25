"""Test direct joint-trajectory control without a running MoveIt graph."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from rclpy.duration import Duration

from visual_grasping.configuration import approach_reaches_grasp, select_strategy
from visual_grasping.planning_execution.control_strategies import CONTROLLERS, direct
from visual_grasping.planning_execution.control_strategies.mpc import Reference, ReplanRequired


@pytest.mark.parametrize("name", ["ik_interp", "curobo"])
def test_direct_dispatch(name):
    """Both direct strategies complete insertion and do not instantiate an MPC controller."""
    config = dict(target_tracker="foundationpose")
    select_strategy(config, name)
    assert CONTROLLERS[name] is direct.execute
    assert approach_reaches_grasp(config)
    assert "horizon" not in config[name]
    assert config[name]["update_translation_m"] == .005
    for invalid in ({"update_rotation_deg": 0}, {"approach_scale": 1.5},
                    {"max_velocity_rad_s": float("nan")}):
        with pytest.raises(ValueError):
            select_strategy(dict(target_tracker="foundationpose", **{name: invalid}), name)


def test_replacement_starts_at_measured_stop():
    """Discard the executed prefix while keeping the final goal even after an overshoot."""
    path = np.linspace(0., .1, 6)[:, None] * np.ones((1, 6))
    stopped = path[3] + .001
    rest = direct.remaining_path(path, stopped)
    np.testing.assert_allclose(rest, np.vstack((stopped, path[4:])))
    assert len(direct.remaining_path(path, path[-1])) == 2
    pytest.importorskip("casadi")
    samples = direct.sample_path(Reference.from_samples(rest, .06))
    assert len(samples) == 4
    np.testing.assert_allclose(samples[[0, -1]], rest[[0, -1]])


def test_timing_and_collision_checks():
    """Reject invalid or colliding retimed paths before building an action."""
    model = Mock()
    model.names.return_value = [f"joint{i}" for i in range(1, 7)]
    joints = np.linspace(0., .08, 3)[:, None] * np.ones((1, 6))
    timed = np.column_stack(([0., .12, .24], joints))
    model.retime.return_value = timed
    args = model, joints, (np.ones(6), np.ones(6)), .02, np.eye(4)
    model.valid_horizon.return_value = False
    with pytest.raises(ReplanRequired, match="rejected"):
        direct.timed_path(*args)
    model.valid_horizon.return_value = True
    trajectory, returned, seconds = direct.timed_path(*args)
    assert len(model.valid_horizon.call_args.args[0]) > len(joints)
    assert len(trajectory.points) == 2
    np.testing.assert_allclose(returned, joints)
    assert trajectory.points[-1].time_from_start == Duration(seconds=seconds).to_msg()
    assert not trajectory.points[-1].velocities
    for index, value in [((2, 0), .12), ((1, 1), np.nan), ((2, 1), .1), ((1, 1), 3.2)]:
        model.retime.return_value = timed.copy()
        model.retime.return_value[index] = value
        with pytest.raises(ReplanRequired):
            direct.timed_path(*args)


def test_wait_for_measured_stop():
    """Wait past the cancellation acknowledgment until residual velocity is small."""
    planner = Mock()
    states = [SimpleNamespace(joint_state=SimpleNamespace(name=["joint1"], position=[0.], velocity=[v]))
              for v in [.3, .1, .01]]
    planner.state.side_effect = states
    assert direct.stopped_state(planner, ["joint1"]) is states[-1]
    assert planner.state.call_count == 3


@pytest.mark.parametrize("phase,age", [("pregrasp", .05), ("descent", .05), ("pregrasp", .39)])
def test_action_replacement_uses_feedback(monkeypatch, phase, age):
    """Cancel on a changed visual target and never send a path computed from a stale frame."""
    pytest.importorskip("casadi")
    names = [f"joint{i}" for i in range(1, 7)]
    ctx, tracker, gpu, model = Mock(), Mock(), Mock(), Mock()
    model.names.return_value = names
    state = SimpleNamespace(name=names + ["left_finger_joint"], position=[0.] * 7, velocity=[0.] * 7)
    ctx.planner.state.return_value = SimpleNamespace(joint_state=state)
    ctx.planner.node.get_clock.return_value.now.return_value.nanoseconds = 100
    ctx.planner.segment.return_value = SimpleNamespace(
        joint_names=names, points=[SimpleNamespace(positions=[.1] * 6,
                                                   time_from_start=Duration(seconds=.4).to_msg())])
    tracker.log = dict(samples=[{"age_s": age}], direct_paths=[], retargets=0)
    tracker.limits = dict(approach_scale=.15, max_frame_age_s=.35,
                          update_translation_m=.005, update_rotation_deg=3.)
    tracker.aligned.return_value = False

    def observed(x):
        """Translate the selected TCP along X without changing its orientation."""
        pose = np.eye(4)
        pose[0, 3] = x
        return SimpleNamespace(pregrasp=pose, candidate=SimpleNamespace(pose=pose, stamp_ns=100),
                               world_object=Mock(), mesh=None, center_m=pose[:3, 3])

    original, moved = observed(0.), observed(.008)
    tracker.stationary.side_effect = [original, original, moved, moved]
    tracker.sample.return_value = moved
    monkeypatch.setattr(direct, "path_model", Mock(return_value=model))
    monkeypatch.setattr(direct, "service", Mock())
    monkeypatch.setattr(direct, "serialize_message", Mock())
    ik = Mock()
    monkeypatch.setattr(direct, "IKInterpolation", ik)
    path = np.linspace(np.zeros(6), np.full(6, .1), 11)
    ik.return_value.path.side_effect = [path.copy(), path.copy()]
    gpu.correct.return_value = Reference.from_samples(path, .04)
    retime = Mock(return_value=(Mock(), path, .4))
    monkeypatch.setattr(direct, "timed_path", retime)

    def move(trajectory, monitor):
        """Simulate an interrupted move, then a second action at the updated goal."""
        state.position[:6] = [.04] * 6
        monitor()

    ctx.executor.move.side_effect = move
    args = (ctx, tracker, phase, None, None, gpu, float("inf"))
    if age > .35:
        with pytest.raises(direct.PauseApproach, match="expired"):
            direct.follow(*args)
        ctx.executor.move.assert_not_called()
        return
    assert direct.follow(*args) is moved
    assert [p["status"] for p in tracker.log["direct_paths"]] == ["redirect", "completed"]
    assert tracker.log["retargets"] == 1
    assert gpu.correct.call_count == (2 if phase == "pregrasp" else 0)
    assert ik.call_count == (2 if phase == "descent" else 0)
    np.testing.assert_allclose(retime.call_args.args[1][0], .04)
