"""Check predictive path following, goal feedback and the ROS command boundary."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from rclpy.duration import Duration
from rclpy.time import Time
from scipy.spatial.transform import Rotation

from visual_grasping.configuration import approach_reaches_grasp, select_strategy
from visual_grasping.planning_execution.control_strategies.feedback import PauseApproach
from visual_grasping.planning_execution.control_strategies.ik_interp_mpc import IKInterpolationMPC
from visual_grasping.planning_execution.control_strategies.mpc import (
    PathMPC, Reference, ReplanRequired, collision_samples,
)
from visual_grasping.planning_execution.control_strategies.mpc_control import RollingControl


def options(**overrides):
    """Resolve the same MPC defaults used by the task."""
    config = dict(target_tracker="foundationpose", mpc=overrides)
    select_strategy(config, "mpc")
    assert approach_reaches_grasp(config)
    return dict(config["mpc"], max_frame_age_s=.35)


@pytest.mark.parametrize("bad", [
    {"horizon": 1}, {"horizon": 4.5}, {"step_s": .5}, {"smoothness": 0.},
    {"position_weight": float("nan")}, {"approach_scale": 1.1}, {"rate_weight": 0.},
    {"position_response": 1.1}, {"max_correction_rad": .35}, {"max_path_error_rad": -1.},
])
def test_invalid_mpc_settings(bad):
    """Reject invalid control budgets and obsolete retargeting options."""
    with pytest.raises(ValueError):
        options(**bad)


def reference(points):
    """Construct a nominal trajectory whose columns are in reverse joint order."""
    pytest.importorskip("casadi")
    names = list("abcdef")
    samples = [SimpleNamespace(positions=pose[::-1], time_from_start=Duration(seconds=t).to_msg())
               for t, pose in points]
    plan = SimpleNamespace(joint_names=names[::-1], points=samples)
    return Reference(plan, names, np.zeros(6))


def problem(points=None, interpolate_ik=False, **settings):
    """Use Cartesian XYZ and a rotary wrist as a differentiable test plant."""
    cs = pytest.importorskip("casadi")
    pytest.importorskip("csnlp")
    q = cs.SX.sym("q", 6)
    wrist = cs.SX.eye(4)
    wrist[:3, 3] = q[:3]
    wrist[0, 0] = wrist[1, 1] = cs.cos(q[5])
    wrist[1, 0] = cs.sin(q[5])
    wrist[0, 1] = -wrist[1, 0]
    tcp = cs.Function("test_tcp", [q], [wrist])
    ref = reference(points or [(1., np.zeros(6))])
    if interpolate_ik:
        pytest.importorskip("osqp")
        config = dict(target_tracker="foundationpose", ik_interp_mpc=settings)
        select_strategy(config, "ik_interp_mpc")
        assert approach_reaches_grasp(config)
        return IKInterpolationMPC(config["ik_interp_mpc"], np.tile([-.5, .5], (6, 1)),
                         np.full(6, .6), np.full(6, 1.6), ref, tcp)
    return PathMPC(options(**settings), np.tile([-.5, .5], (6, 1)),
                   np.full(6, .6), np.full(6, 1.6), ref, tcp)


def test_interpolation_alias_preserves_existing_parameters():
    """Normalize old YAML and command overrides without losing tuned IK limits."""
    config = dict(target_tracker="foundationpose", control_strategy="legacy_mpc",
                  legacy_mpc={"max_correction_rad": .21})
    assert select_strategy(config) == "ik_interp_mpc"
    assert select_strategy(config, "legacy_mpc") == "ik_interp_mpc"
    assert config["ik_interp_mpc"]["max_correction_rad"] == .21
    assert "legacy_mpc" not in config


def test_interpolated_ik_endpoint_correction_and_lag():
    """Use measured lag to advance the corrected path without deforming the original."""
    mpc = problem(interpolate_ik=True)
    q = np.zeros(6)
    goal = np.eye(4)
    goal[1, 3] = .02
    _, targets, speed, progress = mpc.solve(q, .5, goal, q)
    np.testing.assert_allclose(mpc.path([0., .5, 1.])[:, 1], [0., .01, .02], atol=1e-6)
    assert progress[0] == pytest.approx(.5 + .05 * (1 - .01 / .06), abs=1e-6)
    assert 0 < targets[0, 1] < .01
    assert np.max(np.abs(np.diff(np.vstack([q, speed]), axis=0))) <= .0801
    assert np.max(np.abs(speed[-1])) < .0001
    goal[1, 3] = -.02
    _, targets, _, progress = mpc.solve(q, 1., goal, q)
    assert targets[0, 1] < 0
    np.testing.assert_allclose(mpc.reference.path(1.), 0.)
    goal[1, 3] = .4
    with pytest.raises(ReplanRequired, match="IK budget") as failure:
        mpc.solve(q, 1., goal, q)
    assert failure.value.kind == "endpoint_ik"


def test_goal_changes_move_the_arm_without_editing_the_path():
    """Translation and rotation enter the cost even with a fixed reference."""
    mpc = problem()
    q = np.zeros(6)
    goal = np.eye(4)
    goal[1, 3] = .02
    goal[:3, :3] = Rotation.from_euler("z", -.12).as_matrix()
    _, targets, _, _ = mpc.solve(q, 0., goal, q)
    assert targets[0, 1] > 0 and targets[0, 5] < 0
    goal[1, 3] *= -1
    goal[:3, :3] = goal[:3, :3].T
    _, targets, _, _ = mpc.solve(q, 0., goal, q)
    assert targets[0, 1] < 0 and targets[0, 5] > 0
    np.testing.assert_allclose(mpc.reference.path(1.), 0.)


def test_rolling_feedback_and_braking():
    """Track a goal reversal and enforce actuator and terminal constraints."""
    mpc = problem()
    q = previous = np.zeros(6)
    goal = np.eye(4)
    for i in range(55):
        goal[1, 3] = .02 if i < 6 else -.02
        states, targets, speed, progress = mpc.solve(q, 1., goal, previous)
        np.testing.assert_allclose(states, q + .19 * mpc.dt * np.cumsum(speed, axis=0))
        np.testing.assert_allclose(targets[0], q + mpc.dt * speed[0])
        assert np.max(np.abs(targets)) <= .5
        assert np.max(np.abs(speed)) <= .6001
        assert np.max(np.abs(np.diff(np.vstack([previous, speed]), axis=0))) <= .0801
        assert np.max(np.abs(speed[-1])) < .0001
        np.testing.assert_allclose(progress, 1.)
        q, previous = states[0], speed[0]
    assert q[1] == pytest.approx(-.02, abs=.001)


def test_reference_and_infeasible_commands():
    """Keep intermediate waypoints and reject commands that cannot brake in bounds."""
    path = reference([(.25, [.2, .4, 0., 0., 0., 0.]), (1., [.3, .1, 0., 0., 0., 0.])])
    np.testing.assert_allclose(np.array(path.path(.25))[:2, 0], [.2, .4])
    samples = collision_samples(np.zeros(6), np.array(path.path(np.array([[.25, 1.]]))).T)
    assert np.max(np.abs(np.diff(samples, axis=0))) <= .010001
    mpc = problem()
    with pytest.raises(ReplanRequired):
        mpc.solve(np.full(6, .5), 0., np.eye(4), np.full(6, .5))


def test_optimized_progress_tracks_a_corner():
    """The optimizer selects path progress while pursuing an offset endpoint."""
    mpc = problem([(.6, [.24, 0., 0., 0., 0., 0.]), (1.2, [.24, .24, 0., 0., 0., 0.])])
    q = v = np.zeros(6)
    s = 0.
    goal = np.eye(4)
    goal[:2, 3] = [.24, .24]
    max_error = 0.
    for i in range(145):
        if i == 16:
            goal[1, 3] += .02
        states, _, speeds, steps = mpc.solve(q, s, goal, v)
        assert s <= steps[0] <= s + mpc.dt + 1e-5
        q, v, s = states[0], speeds[0], steps[0]
        max_error = max(max_error, min(abs(q[1]), abs(q[0] - .24)))
        if i == 24:
            assert 0. < s < .9
    assert max_error < .07
    assert s == mpc.reference.duration
    np.testing.assert_allclose(q[:2], goal[:2, 3], atol=.001)


def test_command_requires_fresh_observation_and_collision_free_prediction(monkeypatch):
    """Advance only after publishing a checked position, including the hold endpoint."""
    loop = RollingControl.__new__(RollingControl)
    loop.problem = problem()
    loop.reference = loop.problem.reference
    loop.options = options()
    loop.names = [f"joint{i}" for i in range(6)]
    loop.log = {"watchdog_holds": 0, "mpc_steps": []}
    loop.ctx, loop.node, loop.publisher, loop.model = Mock(), Mock(), Mock(), Mock()
    loop.node.get_clock().now.return_value = Time(seconds=1)
    state = loop.ctx.planner.joints
    state.name = loop.names + ["left_finger_joint"]
    state.position = state.velocity = [0.] * 7
    state.header.stamp = Time(seconds=1).to_msg()
    loop.step = Duration(seconds=.05).to_msg()
    loop.goal = np.eye(4)
    loop.goal[0, 3] = .04
    loop.stamp, loop.expires, loop.last_tick = 0, float("inf"), None
    loop.progress, loop.phase, loop.delta = 0., "pregrasp", np.eye(4)
    loop.step_once()
    loop.publisher.publish.assert_not_called()
    assert loop.log["watchdog_holds"] == 1
    loop.stamp = 950_000_000
    loop.model.valid_horizon.return_value = False
    with pytest.raises(ReplanRequired, match="collision") as failure:
        loop.step_once()
    assert failure.value.kind == "horizon"
    loop.publisher.publish.assert_not_called()
    assert loop.progress == 0.
    loop.model.valid_horizon.return_value = True
    loop.step_once()
    message = loop.publisher.publish.call_args.args[0]
    assert len(message.points) == 1 and message.points[0].time_from_start == loop.step
    checked = loop.model.valid_horizon.call_args.args[0]
    assert any(np.allclose(q, message.points[0].positions) for q in checked)
    assert loop.progress > 0.
    loop.node.get_clock().now.side_effect = [Time(seconds=1.29), Time(seconds=1.31)]
    state.header.stamp = Time(seconds=1.28).to_msg()
    with pytest.raises(PauseApproach, match="deadline"):
        loop.step_once()
    loop.publisher.publish.assert_called_once()
    miss, = loop.log["mpc_deadline_misses"]
    assert miss["frame_expired_ros"] and not miss["frame_expired_wall"]
    assert miss["ros_age_after_ms"] == pytest.approx(360.)

    # Keep ROS time fixed while independently exhausting each wall-clock budget.
    loop.node.get_clock().now.side_effect = None
    state.header.stamp = Time(seconds=1).to_msg()
    for finish, expires, late, stale in [(1.06, 2., True, False), (1.01, 1.005, False, True),
                                         (1.06, 1.005, True, True)]:
        loop.expires = expires
        times = [1., 1., 1.002, finish, finish]
        with monkeypatch.context() as patch:
            patch.setattr("visual_grasping.planning_execution.control_strategies.mpc_control.time",
                          SimpleNamespace(monotonic=Mock(side_effect=times)))
            with pytest.raises(PauseApproach, match="deadline"):
                loop.step_once()
        miss = loop.log["mpc_deadline_misses"][-1]
        assert miss["compute_overrun"] == late
        assert miss["frame_expired_wall"] == stale
        assert not miss["frame_expired_ros"]
        assert miss["solve_ms"] == 2. and miss["check_ms"] == pytest.approx((finish - 1.002) * 1000)
    loop.publisher.publish.assert_called_once()


def test_forecast_on_stationary_observations():
    """Keep a static near-pi tool orientation continuous across exposures and a camera gap."""
    from visual_grasping.planning_execution.control_strategies.forecast import TargetForecast

    config = dict(target_tracker="foundationpose", ik_interp_mpc=dict(prediction="kalman"))
    select_strategy(config, "ik_interp_mpc")
    forecast = TargetForecast(dict(config["ik_interp_mpc"], max_frame_age_s=.35))
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler("y", 180, degrees=True).as_matrix()
    pose[0, 3] = .45
    forecast.observe(pose, 100_000_000)
    forecast.observe(pose, 200_000_000)
    poses = forecast.horizon(350_000_000, .05, 12)
    np.testing.assert_allclose(poses, np.tile(pose, (13, 1, 1)))
    # A small measurement residual must propagate to distinct future references.
    observed = pose.copy()
    observed[0, 3] += .001
    forecast.observe(observed, 300_000_000)
    earlier = forecast.horizon(300_000_000, .05, 12)
    later = forecast.horizon(400_000_000, .05, 12)
    assert earlier[-1, 0, 3] > earlier[0, 0, 3]
    np.testing.assert_allclose(earlier[2:], later[:-2])
    forecast.observe(pose, 1_000_000_000)
    np.testing.assert_allclose(forecast.horizon(1_000_000_000, .05, 12), np.tile(pose, (13, 1, 1)))


def test_predicted_joint_targets_preserve_static_solution():
    """A constant visual horizon must reproduce the original IK interpolation solution."""
    baseline, forecast = (problem(interpolate_ik=True) for _ in range(2))
    goal = np.eye(4)
    goal[1, 3] = .01
    q = np.zeros(6)
    targets = np.tile(goal, (forecast.n + 1, 1, 1))
    expected = baseline.solve(q, .7, goal, q)
    actual = forecast.solve(q, .7, targets, q)
    for lhs, rhs in zip(expected, actual):
        np.testing.assert_allclose(lhs, rhs, atol=1e-8)
    targets[-1, 0, 3] = .5
    with pytest.raises(ReplanRequired, match="IK budget"):
        forecast.solve(q, .7, targets, q)
    with pytest.raises(ValueError, match="per MPC step"):
        forecast.solve(q, .7, targets[1:], q)
