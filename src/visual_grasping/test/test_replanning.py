"""Verify IK-MPC retry decisions between measured stops and preset changes."""

from types import SimpleNamespace
from unittest.mock import Mock, call

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from visual_grasping.configuration import select_strategy
from visual_grasping.planning_execution.control_strategies import mpc_control, run_tracked
from visual_grasping.planning_execution.control_strategies.feedback import PauseApproach
from visual_grasping.planning_execution.control_strategies.mpc import ReplanRequired
from visual_grasping.planning_execution.control_strategies.replanning import (
    ApproachRetries, ReferenceProgress, approach_budget,
)


def test_adaptive_timeout_keeps_a_floor_and_ceiling():
    """Bound the duration-based budget even for short and extremely long paths."""
    timing = dict(duration_scale=4.5, maximum_s=60., stall_s=4.)
    options = dict(timeout_s=32., adaptive_timeout=timing)
    assert [approach_budget(options, length) for length in (2., 10., 20.)] == [32., 45., 60.]


def test_stall_window_counts_reference_progress_only():
    """Track cumulative ticks and exclude settling at the endpoint."""
    watch = ReferenceProgress(0., dict(step_s=.05, adaptive_timeout=dict(stall_s=4.)))
    assert not watch.stalled(3., .03, 2.)
    assert not watch.stalled(4., .06, 2.)
    assert watch.stalled(8., .09, 2.)
    assert not watch.stalled(13., 2., 2.)


@pytest.mark.parametrize("bad", [None, {}, {"maximum_s": 20}, {"stall_s": 0}, {"duration_scale": float("nan")}])
def test_adaptive_budget_rejects_invalid_settings(bad):
    """Reject partial, nonfinite, or inconsistent adaptive timeout settings."""
    if bad:
        bad = dict(dict(maximum_s=60., duration_scale=4.5, stall_s=4.), **bad)
    with pytest.raises(ValueError, match="adaptive_timeout"):
        select_strategy(dict(target_tracker="foundationpose", ik_interp_mpc={"adaptive_timeout": bad}),
                        "ik_interp_mpc")


def tcp(x=0., angle=0.):
    """Return a TCP pose at x meters with yaw in degrees."""
    pose = np.eye(4)
    pose[0, 3] = x
    pose[:3, :3] = Rotation.from_euler("z", angle, degrees=True).as_matrix()
    return pose


@pytest.fixture
def setup_retry():
    """Provide a live preset with one replacement and three possible replans."""
    options = dict(reselect_on_stall=True, max_replans=3, position_tolerance_m=.003,
                   rotation_tolerance_deg=4., direct_grasp=True)
    config = dict(grasp_generator="preset", target_tracker="foundationpose",
                  ik_interp_mpc=options, preset={"max_reselections": 1})
    select_strategy(config, "ik_interp_mpc")
    ctx = SimpleNamespace(config=config, reselect=Mock(), measured_tcp=Mock(return_value=tcp()),
                          report=dict(stage="approach", candidate=dict(index=55)))
    return ctx, options


@pytest.mark.parametrize("kind", ["endpoint_ik", "command_ik", "horizon", "closure_sweep"])
def test_tracker_motion_is_not_arm_progress(setup_retry, kind):
    """Compare both measured stops to a fixed goal even when vision moves it closer."""
    ctx, options = setup_retry
    policy = ApproachRetries(ctx, options, "grasp")
    error = ReplanRequired("blocked", kind=kind)
    assert policy.interruption("grasp", 0, error, tcp(.1))["decision"] == "replan"
    ctx.measured_tcp.return_value = tcp(.001)
    event = policy.interruption("grasp", 1, error, tcp(.04))
    assert event["decision"] == "reject_stalled"
    assert event["progress_m"] == pytest.approx(.001)
    assert event["candidate_index"] == 55


@pytest.mark.parametrize("goal,stop", [
    (tcp(.12), tcp(.025)), (tcp(.1, 18.), tcp(.001, 6.)), (tcp(.004), tcp(.002)),
])
def test_keep_progressing_grasp(setup_retry, goal, stop):
    """Keep a grasp when translation, rotation or reaching tolerance shows progress."""
    ctx, options = setup_retry
    policy = ApproachRetries(ctx, options, "grasp")
    error = ReplanRequired("blocked", kind="endpoint_ik")
    policy.interruption("grasp", 0, error, goal)
    ctx.measured_tcp.return_value = stop
    assert policy.interruption("grasp", 1, error, goal)["decision"] == "replan"


@pytest.mark.parametrize("other", [PauseApproach("stale"), ReplanRequired("blocked", kind="horizon"),
                                   ReplanRequired("inaccurate", kind="solver")])
def test_distinct_interruptions_reset_history(setup_retry, other):
    """Keep transient failures separate and preserve the original budget."""
    ctx, options = setup_retry
    policy = ApproachRetries(ctx, options, "grasp")
    error = ReplanRequired("blocked", kind="endpoint_ik")
    for retry, problem in enumerate((error, other, error)):
        assert policy.interruption("grasp", retry, problem, tcp(.1))["decision"] == "replan"
    expected = "abort" if isinstance(other, PauseApproach) else "reject"
    assert policy.interruption("grasp", 3, other, tcp(.1))["decision"] == expected


@pytest.mark.parametrize("reason", ["disabled", "last", "online", "two_stage", "no_callback"])
def test_no_early_rejection_outside_live_presets(setup_retry, reason):
    """Preserve retries for other routes, old configs and the last available attempt."""
    ctx, options = setup_retry
    if reason == "disabled":
        options.pop("reselect_on_stall")
    elif reason == "last":
        ctx.report["reselections"] = [{"from_index": 2}]
    elif reason == "online":
        ctx.config["grasp_generator"] = "graspgenx"
    elif reason == "no_callback":
        ctx.reselect = None
    phase = "pregrasp" if reason == "two_stage" else "grasp"
    policy = ApproachRetries(ctx, options, phase)
    for retry in range(3):
        error = ReplanRequired("blocked", kind="endpoint_ik")
        assert policy.interruption(phase, retry, error, tcp(.1))["decision"] == "replan"
    ctx.measured_tcp.assert_not_called()


def test_stall_releases_controller_before_fresh_selection(setup_retry, monkeypatch):
    """Exercise the real retry loop, fresh observation and reset on the next preset."""
    ctx, options = setup_retry
    ctx.planner = Mock()
    ctx.pick = Mock()
    ctx.pick.candidate.pose = tcp(.1)
    ctx.check_clearance = Mock()
    feedback = Mock(limits=options, log=dict(replans=0, pauses=0))
    feedback.stationary.return_value = ctx.pick
    feedback.aligned.return_value = False
    for name in ("path_model", "motion_limits", "checked_tcp"):
        monkeypatch.setattr(mpc_control, name, Mock())
    options["reuse_preflight"] = True
    reuse = Mock(side_effect=["original", "replacement"])
    monkeypatch.setattr(mpc_control, "reusable_grasp", reuse)
    loop = Mock(closed=True)
    error = ReplanRequired("blocked", kind="endpoint_ik")
    loop.run.side_effect = [error, error, error, "done"]
    monkeypatch.setattr(mpc_control, "RollingControl", Mock(return_value=loop))

    def replace(context, rejected):
        """Require a stopped controller and an updated observation before switching."""
        context.planner.node.destroy_publisher.assert_called_once()
        assert rejected.reason == "mpc_stalled"
        assert feedback.stationary.call_args == call("reselect")
        context.report["reselections"] = [{"from_index": 55}]
        context.report["candidate"]["index"] = 61
        return context.pick

    ctx.reselect = replace
    assert run_tracked(ctx, feedback, mpc_control.execute) == ("done", None)
    # The retry of each interrupted reference must use fresh planning.
    assert reuse.call_count == 2
    assert ctx.planner.segment.call_count == 2
    assert feedback.log["replans"] == 2
    assert [(e["candidate_index"], e["attempt"], e["decision"]) for e in feedback.log["mpc_interruptions"]] == [
        (55, 1, "replan"), (55, 2, "reject_stalled"), (61, 1, "replan"),
    ]


def test_stall_flag_must_be_boolean():
    """Reject a string that would enable switching by truthiness."""
    with pytest.raises(ValueError, match="reselect_on_stall"):
        select_strategy(dict(target_tracker="foundationpose", ik_interp_mpc={"reselect_on_stall": "false"}),
                        "ik_interp_mpc")
