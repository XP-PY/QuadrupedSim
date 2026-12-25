"""Regression tests for the preset IK-MPC grasp endpoint comparison."""

from unittest.mock import Mock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from visual_grasping.configuration import select_strategy
from visual_grasping.planning_execution.endpoint_ranking import endpoint_metrics, probe_motions
from visual_grasping.planning_execution.path import PathRanking, path_metrics
from visual_grasping.planning_execution.target_mesh import TargetMesh


def settings(**overrides):
    """Use the nominal IK limit and a small search budget for unit tests."""
    options = dict(enabled=True, extra_attempts=2)
    options.update(overrides)
    config = dict(target_tracker="foundationpose", preset=dict(ranking=dict(candidates=3, extra_attempts=1)),
                  ik_interp_mpc=dict(direct_grasp=True, endpoint_ranking=options))
    select_strategy(config, "ik_interp_mpc")
    return config


@pytest.mark.parametrize("options", [
    dict(enabled="false"), dict(translation_m=-1.), dict(rotation_deg=np.nan),
    dict(rotation_deg=180.), dict(extra_attempts=True), dict(extra_attempts=-1),
])
def test_invalid_settings(options):
    """Reject invalid probes before querying the motion planner."""
    with pytest.raises(ValueError, match="endpoint_ranking"):
        settings(**options)


def test_rigid_probes_use_registered_origin_and_axes():
    """Rotate a tilted CAD and an off-center grasp about the same fixed point."""
    mesh = np.eye(4)
    mesh[:3, :3] = Rotation.from_euler("xy", [40, 25], degrees=True).as_matrix()
    mesh[:3, 3] = [.55, -.32, .05]
    options = settings()["ik_interp_mpc"]["endpoint_ranking"]
    probes = dict(probe_motions(mesh, options, True))
    assert len(probes) == 10 and "rz+1" not in probes
    np.testing.assert_allclose(probes["tz-1"][:3, 3], [0., 0., -.003])
    local = np.linalg.inv(mesh) @ probes["rx+1"] @ mesh
    np.testing.assert_allclose(local[:3, 3], 0., atol=1e-12)
    np.testing.assert_allclose(local[:3, :3], Rotation.from_euler("x", 3., degrees=True).as_matrix(), atol=1e-12)
    np.testing.assert_allclose(probes["rx-1"] @ probes["rx+1"], np.eye(4), atol=1e-12)


def evaluate(gain=1., margin=1., valid=True, axial=False):
    """Run the actual local IK with a differentiable Cartesian wrist near a joint limit."""
    cs = pytest.importorskip("casadi")
    q = cs.SX.sym("q", 6)
    pose = cs.SX.eye(4)
    pose[:3, 3] = cs.vertcat(gain * q[0], q[1], .15 + q[2])
    for i in range(3):
        j, k = (i + 1) % 3, (i + 2) % 3
        turn = cs.SX.eye(4)
        turn[j, j] = turn[k, k] = cs.cos(q[i + 3])
        turn[k, j] = cs.sin(q[i + 3])
        turn[j, k] = -turn[k, j]
        pose = pose @ turn
    tcp = cs.Function("test_tcp", [q], [pose])
    model = Mock()
    model.names.return_value = list("abcdef")
    bounds = np.tile([-1., 1.], (6, 1))
    bounds[0, 1] = margin
    model.position_limits.return_value = bounds
    model.valid_horizon.return_value = valid
    tool = dict(min_gap_m=0., max_gap_m=.12, finger_width_m=.01, finger_span_m=.02,
                finger_depth_m=.04, mount_tcp_m=np.zeros(3), finger_sweep_center_m=np.zeros(3))
    mesh = TargetMesh([], np.array([[0., 0., -.025]]), np.array(tcp(np.zeros(6))), .0)
    config = settings()
    if axial:
        config["preset_symmetry"] = "axial"
    return endpoint_metrics(model, tcp, np.zeros(6), np.diag([gain, 1., 1., 1., 1., 1.]),
                            0., mesh, tool, config)


def test_endpoint_prefers_room_to_correct():
    """Distinguish low manipulability, tight joint limits, IK budget and collision."""
    good = evaluate()
    assert good["passed"] == good["total"] == 12
    # A pure rotary error contributes two columns to the weighted IK residual.
    angular_tolerance = 1e-5 / (.2 * np.sqrt(2))
    assert good["reserve_rad"] == pytest.approx(.35 - np.deg2rad(3), abs=angular_tolerance)
    assert evaluate(axial=True)["passed"] == 10
    assert good["score"] > evaluate(gain=.1)["score"]
    assert good["score"] > evaluate(margin=.1)["score"]
    limited = evaluate(margin=.002)
    assert limited["limiting_joint"] == "a"
    assert set(limited["failures"]) == {"tx+1"}
    weak = evaluate(gain=.005)
    assert set(weak["failures"]) == {"tx-1", "tx+1"}
    assert weak["reserve_rad"] == 0 and weak["score"] < good["score"]
    assert evaluate(valid=False)["passed"] == 0


@pytest.mark.parametrize("strategy", ["ik_interp_mpc", "mpc", "curobo_mpc"])
def test_bounded_search_preserves_fallback(strategy):
    """Only a weak single-goal IK grasp can extend the preflight search."""
    config = settings()
    config["control_strategy"] = strategy
    ranking = PathRanking(None, config, None, object(), {})
    ranking.metrics = Mock(return_value=dict(score=.4, endpoint=dict(failures={"tx+1": "IK"})))
    assert not ranking.consider(1, None, "first", None, (None, None))
    assert not ranking.allow({"yaw_deg": 5})
    assert ranking.allow(None)
    if strategy == "ik_interp_mpc":
        assert ranking.allow(None)
        assert ranking.allow(None)
    assert not ranking.allow(None)
    assert ranking.best == "first"


def test_short_wrist_path_breaks_tie_after_clearance_checks():
    """Prefer less joint-six travel without outranking a safe finger margin."""
    cfg = settings()
    cfg["ik_interp_mpc"]["approach_ranking"] = dict(
        enabled=True, min_visible_fraction=.5, preferred_clearance_m=.006, wrist_travel_weight=.1)
    ranking = PathRanking(None, cfg, None, object(), {})
    ranking.metrics = Mock(side_effect=[
        dict(score=.8, endpoint=dict(failures={}), min_visible_fraction=.9,
             finger_clearance_m=gap, wrist_travel_rad=travel)
        for gap, travel in ((.01, 2.), (.01, 1.), (.003, .2))
    ])
    for index in range(3):
        ranking.consider(index, None, index, None, (None, None))
    assert ranking.best == 1


def test_full_coverage_cancels_extra_search():
    """Stop using reserve preflights as soon as the tested set covers every direction."""
    ranking = PathRanking(None, settings(), None, object(), {})
    ranking.metrics = Mock(side_effect=[
        dict(score=.785, endpoint=dict(failures={"ry-1": "IK"})),
        dict(score=.782, endpoint=dict(failures={})),
    ])
    assert not ranking.consider(1, None, "first", None, (None, None))
    assert ranking.allow(None)
    assert ranking.consider(2, None, "second", None, (None, None))
    assert ranking.best == "second" and not ranking.allow(None)
    assert [r["full_coverage"] for r in ranking.rows] == [False, True]


def test_weaker_coverage_cannot_replace_a_robust_path():
    """A later candidate with a higher visibility score must pass all probes to win."""
    ranking = PathRanking(None, settings(), None, object(), {})
    ranking.metrics = Mock(side_effect=[
        dict(score=.7, endpoint=dict(failures={})),
        dict(score=.9, endpoint=dict(failures={"tx-1": "collision"})),
    ])
    assert not ranking.consider(1, None, "first", None, (None, None))
    assert ranking.allow(None)
    assert ranking.consider(2, None, "second", None, (None, None))
    assert ranking.best == "first"


def test_partial_coverage_still_selects_a_nominal_path():
    """If every probe set has a miss, retain the best nominally feasible alternative."""
    ranking = PathRanking(None, settings(extra_attempts=0), None, object(), {})
    ranking.metrics = Mock(side_effect=[
        dict(score=.5, endpoint=dict(failures={"tx-1": "limit"})),
        dict(score=.7, endpoint=dict(failures={"tz+1": "IK"})),
    ])
    assert not ranking.consider(1, None, "first", None, (None, None))
    assert ranking.allow(None)
    assert ranking.consider(2, None, "second", None, (None, None))
    assert ranking.best == "second"


@pytest.mark.parametrize("preferences", [
    False, {"enabled": "false"}, {"min_visible_fraction": 0}, {"min_visible_fraction": 1.1},
    {"min_visible_fraction": np.nan}, {"preferred_clearance_m": .001}, {"preferred_clearance_m": np.inf},
])
def test_approach_preferences_are_bounded(preferences):
    """Reject invalid geometric preferences before generating a path."""
    config = settings()
    config["ik_interp_mpc"]["approach_ranking"] = preferences
    with pytest.raises(ValueError, match="approach_ranking"):
        select_strategy(config, "ik_interp_mpc")


def approach_ranking(*rows):
    """Compare preflighted paths with the default view and clearance preferences."""
    config = settings()
    config["ik_interp_mpc"]["approach_ranking"] = {"enabled": True}
    select_strategy(config, "ik_interp_mpc")
    ranking = PathRanking(None, config, None, object(), {})
    ranking.metrics = Mock(side_effect=rows)
    return ranking


def test_midpath_occlusion_precedes_full_endpoint_coverage():
    """A momentary blackout can be hidden by a high path average."""
    samples = np.tile([.03, .03, 1.], (10, 1))
    samples[5, 2] = 0.
    row = path_metrics(samples, [np.eye(2)] * 10, np.zeros((10, 2)), .015)
    assert row["visible_fraction"] == .9 and row["min_visible_fraction"] == 0.
    row.update(finger_clearance_m=.04, endpoint=dict(failures={}))
    ranking = approach_ranking(row, dict(row, min_visible_fraction=.5, score=.6,
                                         endpoint=dict(failures={"ry-1": "IK"})))
    assert not ranking.consider(61, None, "lost", None, (None, None))
    assert ranking.reserve_attempts == 2
    assert ranking.allow(None)
    ranking.consider(55, None, "visible", None, (None, None))
    assert ranking.best == "visible" and not ranking.allow_refinement()


def test_competing_refinement_must_improve_margin():
    """Charge a better approach to the same budget and retain the original on ties."""
    row = dict(min_visible_fraction=.8, finger_clearance_m=.003, score=.7, endpoint=dict(failures={}))
    ranking = approach_ranking(row, dict(row, score=.95), dict(row, finger_clearance_m=.006, score=.5))
    ranking.consider(34, None, "original", None, (None, None))
    change = {"insertion_m": -.005}
    assert ranking.allow_refinement() and ranking.allow(change)
    assert not ranking.consider(51, change, "low", None, (None, None))
    assert ranking.best == "original" and ranking.attempts_left == 0
    assert ranking.allow(change)
    assert ranking.consider(68, change, "higher", None, (None, None))
    assert ranking.best == "higher" and not ranking.allow_refinement()
    assert ranking.reserve_attempts == 0


def test_low_margins_do_not_invalidate_feasible_fallback():
    """A preference must not discard the last executable pick."""
    row = dict(min_visible_fraction=.1, finger_clearance_m=.0025, score=.5, endpoint=dict(failures={}))
    ranking = approach_ranking(row)
    ranking.consider(34, None, "fallback", None, (None, None))
    assert all(ranking.allow(None) for _ in range(3))
    assert not ranking.allow_refinement() and ranking.best == "fallback"
