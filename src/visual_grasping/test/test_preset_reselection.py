"""Test bounded replacement of a tracked grasp before physical insertion."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

from visual_grasping.configuration import load_config
from visual_grasping.interfaces import GraspCandidate
from visual_grasping.planning_execution import preset_reselection as selection
from visual_grasping.planning_execution.control_strategies import run_tracked
from visual_grasping.planning_execution.control_strategies.feedback import ClearanceError, Pick
from visual_grasping.planning_execution.planner import NoPlan, translated
from visual_grasping.planning_execution.target_mesh import TargetMesh


@pytest.fixture
def context(monkeypatch):
    """Provide a stopped arm and a library with one invalidated and two safe grasps."""
    tool = dict(min_gap_m=.01, max_gap_m=.12, finger_width_m=.01, finger_span_m=.02,
                finger_depth_m=.04, finger_sweep_center_m=np.zeros(3), mount_tcp_m=np.zeros(3))
    cfg = dict(preset={"max_reselections": 2}, support_z_m=0., preset_mesh={}, preset_seed=object())
    scene = TargetMesh([], np.zeros((1, 3)), np.eye(4), 0.)
    obs = SimpleNamespace(planning_frame="base", stamp_ns=20)
    rows = [GraspCandidate(translated([.3, 0., z]), "base", 20, .9, gap, "preset", .07)
            for z, gap in ((.023, .04), (.05, .045), (.06, .05))]
    pick = Pick(rows[0], translated([.3, 0., .093]), np.zeros(3), np.ones(3), scene)
    planner = Mock(frame="base")
    planner.state.return_value = "measured"
    executor = Mock()
    executor.require_open.return_value = .12
    ctx = SimpleNamespace(pick=pick, config=cfg, planner=planner, executor=executor,
                          tool=tool, background=np.zeros((0, 3)),
                          report=dict(candidate={"index": 1}, planning_attempts=1, stage="approach"))
    monkeypatch.setattr(selection, "ContactCheck", Mock(return_value=Mock(feasible=Mock(return_value=True))))
    validate = Mock()

    def switch(ctx, error):
        """Use the actual replacement logic with a simulated MoveIt preflight."""
        return selection.switch_preset(ctx, error, rows, obs, None, validate, None)

    ctx.reselect = switch
    return ctx, validate, SimpleNamespace(pick=pick, log={})


def test_reselection_replaces_old_direct_reference(context):
    """Save the replacement path and start together, discarding the previous plan."""
    ctx, validate, _ = context
    ctx.config.update(control_strategy="ik_interp_mpc",
                      ik_interp_mpc=dict(direct_grasp=True, terminal_distance_m=.025))
    ctx.initial_plan = ("obsolete", None, None)
    validate.return_value = ("new", None)
    ctx.reselect(ctx, ClearanceError(ctx.pick, .001))
    assert ctx.initial_plan == ("new", None, None)
    assert ctx.preflight_start is ctx.planner.with_opening.return_value


def test_retry_preserves_seed_and_full_gap(context):
    """Skip an infeasible alternative and apply the object motion only once."""
    ctx, validate, feedback = context
    validate.side_effect = [NoPlan("blocked"), None]
    delta = translated([.01, .02, -.003])

    def execute(ctx, feedback):
        """Reject the first TCP and use a fresh sample for the second controller run."""
        current = feedback.pick.moved(delta, 30)
        if ctx.report["candidate"]["index"] == 1:
            raise ClearanceError(current, 0.)
        assert feedback.pick is ctx.pick
        return current

    result = run_tracked(ctx, feedback, execute)
    assert ctx.report["candidate"]["index"] == 3
    assert ctx.report["candidate"]["opening_m"] == .12
    assert ctx.report["candidate"]["suggested_opening_m"] == .05
    ctx.executor.grip.assert_not_called()
    ctx.planner.with_opening.assert_called_once_with("measured", .12, ctx.tool)
    assert all(c.args[0] is ctx.planner.with_opening.return_value for c in validate.call_args_list)
    assert validate.call_count == 2
    assert ctx.report["reselections"][0]["rejected"] == ["2: blocked"]
    np.testing.assert_allclose(result.candidate.pose[:3, 3], [.31, .02, .057])
    np.testing.assert_allclose(result.mesh.transform, delta)
    np.testing.assert_allclose(np.array(feedback.log["seed_tcp"])[:3, 3], [.3, 0., .06])


@pytest.mark.parametrize("limit", [0, 1, 2, 5])
def test_switches_do_not_cycle(context, limit):
    """Stop on the first exhausted budget or exhausted library, even after repeated errors."""
    ctx, _, feedback = context
    ctx.config["preset"]["max_reselections"] = limit
    visited = []

    def reject(ctx, feedback):
        """Invalidate every selected grasp in sequence."""
        visited.append(ctx.report["candidate"]["index"])
        raise ClearanceError(feedback.pick, .001)

    with pytest.raises(NoPlan if limit > 2 else ClearanceError):
        run_tracked(ctx, feedback, reject)
    assert visited == [1, 2, 3][:limit+1]


def test_controller_failure_is_not_clearance_loss(context):
    """Do not reinterpret timeout, tracker failure or another strategy's errors."""
    ctx, validate, feedback = context
    with pytest.raises(RuntimeError, match="lost"):
        run_tracked(ctx, feedback, Mock(side_effect=RuntimeError("lost")))
    ctx.reselect = None
    with pytest.raises(ClearanceError):
        run_tracked(ctx, feedback, Mock(side_effect=ClearanceError(ctx.pick, 0.)))
    validate.assert_not_called()
    ctx.executor.grip.assert_not_called()


@pytest.mark.parametrize("reason", ["joint_sweep", "moveit", "partial", "alignment", "servo_stall"])
def test_replan_only_after_fresh_tracking(context, reason):
    """Use the latest accepted frame for planning failures before insertion."""
    ctx, validate, feedback = context
    feedback.stationary = Mock(return_value=ctx.pick.moved(translated([.01, 0., 0.]), 31))
    execute = Mock(side_effect=[NoPlan("Rejected", reason), "done"])
    assert run_tracked(ctx, feedback, execute) == "done"
    feedback.stationary.assert_called_once_with("reselect")
    event, = ctx.report["reselections"]
    assert (event["reason"], event["stamp_ns"], event["to_index"]) == (reason, 31, 2)
    assert validate.call_args.args[1].candidate.pose[0, 3] == pytest.approx(.31)


@pytest.mark.parametrize("stage", ["descent", "grip", "lift", "transfer", "place"])
def test_no_switch_after_descent(context, stage):
    """Never interpret a failure after the handoff as a replaceable pick."""
    ctx, validate, feedback = context
    ctx.report["stage"] = stage
    with pytest.raises(NoPlan):
        run_tracked(ctx, feedback, Mock(side_effect=NoPlan("blocked")))
    validate.assert_not_called()
    ctx.executor.grip.assert_not_called()


def test_tracking_failure_blocks_reselection(context):
    """Keep the gripper stationary on a tracking stop during revalidation."""
    ctx, validate, feedback = context
    feedback.stationary = Mock(side_effect=RuntimeError("Tracking lost"))
    with pytest.raises(RuntimeError, match="Tracking lost"):
        run_tracked(ctx, feedback, Mock(side_effect=NoPlan("blocked")))
    validate.assert_not_called()
    ctx.executor.grip.assert_not_called()


def test_replacement_respects_the_full_open_finger_corridor(context):
    """Reject obstacles at the full pad width even if the suggested gaps would fit."""
    ctx, validate, feedback = context
    ctx.background = np.tile([.365, 0., .055], (10, 1))
    with pytest.raises(NoPlan, match="no alternative"):
        run_tracked(ctx, feedback, Mock(side_effect=ClearanceError(ctx.pick, .001)))
    validate.assert_not_called()
    ctx.executor.grip.assert_not_called()


def test_refine_another_row_only_after_raw_candidates_fail(context):
    """Recheck the adjusted grasp in both frames without retrying the rejected row."""
    ctx, validate, feedback = context
    ctx.config["preset_refinement"] = dict(
        enabled=True, insertion_m=.005, lateral_m=0., yaw_deg=0., approach_delta_m=0.,
    )
    validate.side_effect = [NoPlan("blocked"), NoPlan("blocked"), None]
    delta = translated([0., 0., -.003])
    original = ctx.pick.moved(delta, 30)
    execute = Mock(side_effect=[ClearanceError(original, 0.), "done"])
    assert run_tracked(ctx, feedback, execute) == "done"
    event, = ctx.report["reselections"]
    assert event["from_index"] == 1 and event["to_index"] == 2
    assert event["adjustment"] == {"insertion_m": .005}
    assert event["refinement"]["attempts"] == 1
    assert event["clear_originals"] == 2
    assert ctx.pick.candidate.pose[2, 3] == pytest.approx(.055)
    assert validate.call_args.args[1].candidate.pose[2, 3] == pytest.approx(.052)


def test_reselection_can_reach_the_last_offset(context):
    """Try later offsets on remaining rows without returning to the rejected index."""
    ctx, validate, feedback = context
    ctx.config["preset_refinement"] = dict(
        enabled=True, insertion_m=.005, lateral_m=.003, yaw_deg=5., approach_delta_m=.015,
    )
    validate.side_effect = [NoPlan("blocked")] * 17 + [None]
    execute = Mock(side_effect=[ClearanceError(ctx.pick, .001), "done"])
    assert run_tracked(ctx, feedback, execute) == "done"
    event, = ctx.report["reselections"]
    assert event["refinement"]["attempts"] == 16
    assert event["adjustment"] == {"approach_delta_m": -.015}
    assert event["to_index"] == 3


def test_low_clearance_after_correction_excludes_replacement(context):
    """Do not accept a row just because the original frame was clear."""
    ctx, validate, feedback = context
    shifted = ctx.pick.moved(translated([0., 0., -.039]), 30)
    with pytest.raises(NoPlan):
        run_tracked(ctx, feedback, Mock(side_effect=ClearanceError(shifted, -.036)))
    validate.assert_not_called()
    ctx.executor.grip.assert_not_called()


def test_gap_feedback_must_confirm_replacement(context):
    """Never change the jaw opening near obstacles to recover a replacement."""
    ctx, _, feedback = context
    ctx.executor.require_open.side_effect = RuntimeError("Expected fully open jaws.")
    with pytest.raises(RuntimeError, match="fully open"):
        run_tracked(ctx, feedback, Mock(side_effect=ClearanceError(ctx.pick, .001)))
    ctx.executor.grip.assert_not_called()
    assert ctx.report["candidate"]["index"] == 1
    assert ctx.report["reselections"][0]["to_index"] is None


@pytest.mark.parametrize("value", [-1, True, 1.5])
def test_config_requires_nonnegative_limit(tmp_path, value):
    """Reject malformed selection limits before running a grasp."""
    path = tmp_path / "settings.yaml"
    path.write_text(yaml.safe_dump({"preset": {"max_reselections": value}}), encoding="utf-8")
    with pytest.raises(ValueError, match="max_reselections"):
        load_config(path)


def test_reselection_ranks_full_paths_and_restores_winner(context, monkeypatch):
    """Preserve the chosen seed and planner label when the best plan is not last."""
    ctx, validate, feedback = context
    ctx.config["preset"]["ranking"] = {"candidates": 2, "extra_attempts": 1}
    validate.return_value = ("travel", "descend")
    scores = Mock(side_effect=[dict(score=.8), dict(score=.4)])
    monkeypatch.setattr(selection.PathRanking, "metrics", scores)
    ctx.reselect(ctx, ClearanceError(ctx.pick, 0.))
    assert validate.call_count == 2
    assert ctx.report["candidate"]["index"] == 2
    assert [row["selected"] for row in ctx.report["reselections"][0]["path_scores"]] == [True, False]
    ctx.planner.mark_candidate.assert_called_with(2, None)
