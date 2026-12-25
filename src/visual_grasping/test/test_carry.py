"""Verify inward lifts, route selection and execution without moving hardware."""

from unittest.mock import Mock

import numpy as np
import pytest

from visual_grasping.configuration import load_config
from visual_grasping.planning_execution.carry import carry_poses, execute_lift, select_carry
from visual_grasping.planning_execution.planner import NoPlan, translated


def routes(distance=.070, xy=(.6, -.8)):
    """Construct the two options in a base frame away from the positive X axis."""
    cfg = dict(lift_m=.18, placement_clearance_m=.01, lift_clearance_m=.035,
               lift_retraction_m=distance)
    pose = translated([*xy, .02])
    return carry_poses(pose, pose[:3, 3], np.array([.35, .25]), cfg)


def test_radial_lift_keeps_the_destination_and_orientation():
    """Clear the surface before moving inward without reducing the transfer height."""
    direct, inward = routes()
    assert direct.record()["mode"] == "vertical"
    assert inward.record()["mode"] == "toward_base"
    np.testing.assert_allclose(direct.lift[0][1], translated([.6, -.8, .2]))
    np.testing.assert_allclose(inward.lift[0][1], translated([.6, -.8, .055]))
    np.testing.assert_allclose(inward.lift[1][1], translated([.558, -.744, .2]))
    for route in (direct, inward):
        np.testing.assert_allclose(route.placed, translated([.35, .25, .03]))
        np.testing.assert_allclose(route.above, translated([.35, .25, .21]))
    assert len(routes(distance=0)) == 1
    assert len(routes(xy=(0., 0.))) == 1
    assert len(routes(xy=(.03, .02))) == 1


@pytest.mark.parametrize("blocked", [None, "lift", "transfer", "place"])
def test_select_complete_route(blocked):
    """Restart fallback planning at the grasp, including after a late failure."""
    planner = Mock()
    options = routes()
    previous = []

    def segment(name, pose, state, *, preflight):
        """Reject just the requested segment of the first trajectory."""
        assert preflight
        previous.append((name, state))
        if name == blocked and ("lift_clear", "grasp") not in previous:
            raise NoPlan("infeasible")
        return name

    planner.segment.side_effect = segment
    planner.endpoint.side_effect = lambda state, trajectory: trajectory
    route = select_carry(planner, "grasp", options)
    if blocked is None:
        assert route is options[0]
        assert previous == [("lift", "grasp"), ("transfer", "lift"), ("place", "transfer")]
    else:
        assert route is options[1]
        assert previous[-4:] == [("lift_clear", "grasp"), ("lift", "lift_clear"),
                                 ("transfer", "lift"), ("place", "transfer")]


def test_failed_preflight_and_service_errors_propagate():
    """Only geometric failures may trigger the alternative lift."""
    planner = Mock()
    planner.segment.side_effect = NoPlan("collision")
    with pytest.raises(NoPlan, match="collision"):
        select_carry(planner, "grasp", routes())
    assert planner.segment.call_count == 2
    planner.segment.reset_mock()
    planner.segment.side_effect = RuntimeError("unavailable")
    with pytest.raises(RuntimeError, match="unavailable"):
        select_carry(planner, "grasp", routes())
    assert planner.segment.call_count == 1


@pytest.mark.parametrize("slip", [False, True])
def test_execute_measured_lift(slip):
    """Use new measured joints for each leg and stop immediately on lost contact."""
    planner, executor, report = Mock(), Mock(), {}
    planner.state.side_effect = ["closed", "clear", "raised"]
    executor.measure.side_effect = [.002 if slip else .043, .042]
    route = routes()[1]
    if slip:
        with pytest.raises(RuntimeError, match="slipped"):
            execute_lift(planner, executor, route, 0., report)
        assert executor.move.call_count == 1
        assert "gap_after_lift_m" not in report
    else:
        assert execute_lift(planner, executor, route, 0., report) == "raised"
        assert executor.move.call_count == 2
        assert planner.segment.call_args.args[2] == "clear"
        assert report == {"gap_after_lift_clear_m": .043, "gap_after_lift_m": .042}


@pytest.mark.parametrize("distance,clearance", [(-.07, .03), (.07, 0.), (.07, .18), (.07, .2)])
def test_invalid_retraction_configuration(tmp_path, distance, clearance):
    """Reject a negative distance or a vertical leg outside the requested lift."""
    path = tmp_path / "bad.yaml"
    path.write_text(f"pick_place: {{lift_m: .18, lift_clearance_m: {clearance}, "
                    f"lift_retraction_m: {distance}}}\n")
    with pytest.raises(ValueError, match="pick_place"):
        load_config(path)


def test_deferred_delivery_retries_only_after_lifting():
    """Transport IK must not veto a feasible lift, and the release pose must stay fixed."""
    from visual_grasping.planning_execution.carry import plan_transfer

    cfg = dict(lift_m=.18, placement_clearance_m=.01, control_strategy="ik_interp_mpc",
               ik_interp_mpc=dict(closure="follow", retrace_lift=True))
    pose = translated([.6, .2, .02])
    options = carry_poses(pose, pose[:3, 3], np.array([.35, .25]), cfg)
    planner = Mock()
    route = select_carry(planner, "grasp", options)
    assert [call.args[0] for call in planner.segment.call_args_list] == ["lift"]
    planner.segment.reset_mock()
    planner.segment.side_effect = [NoPlan("IK"), "delivery", "release"]
    report = {}
    trajectory, above = plan_transfer(planner, "raised", route, .01, report)
    assert trajectory == "delivery" and report["transfer_lowering_m"] == .01
    np.testing.assert_allclose(above, translated([.35, .25, .20]))
    np.testing.assert_allclose(planner.segment.call_args.args[1], route.placed)
    planner.segment.side_effect = RuntimeError("offline")
    with pytest.raises(RuntimeError, match="offline"):
        plan_transfer(planner, "raised", route, .01, {})


def test_reverse_only_last_measured_insertion():
    """Exclude previous candidates, closure corrections and samples below the held pose."""
    from visual_grasping.planning_execution.carry import reversed_insertion

    model = Mock()
    model.names.return_value = ["joint1"]
    model.forward.side_effect = lambda q: [translated([0., 0., x]) for x in q[:, 0]]
    rows = [("descent", .8), ("pregrasp", .7), ("descent", .18), ("descent", .14),
            ("descent", .11), ("descent", .09), ("closure", .13)]
    tracking = dict(insertion_start_step=2, mpc_joints=["joint1"], mpc_steps=[
        dict(phase=name, measured_rad=[q], target_rad=[.9]) for name, q in rows])
    path = reversed_insertion(tracking, np.array([.10]), model, np.eye(4))
    np.testing.assert_allclose(path[:, 0], [.10, .11, .14, .18])
    with pytest.raises(NoPlan, match="rise"):
        reversed_insertion(tracking, np.array([.2]), model, np.eye(4))
    tracking.pop("insertion_start_step")
    with pytest.raises(NoPlan, match="insertion"):
        reversed_insertion(tracking, np.array([.1]), model, np.eye(4))


def test_retimed_path_requires_payload_clearance():
    """Check the retimed closed-hand path, not the original approach scene."""
    from visual_grasping.planning_execution.control_strategies.direct import timed_path
    from visual_grasping.planning_execution.control_strategies.mpc import ReplanRequired

    model = Mock()
    model.retime.return_value = np.array([[0., .1], [.1, .14], [.2, .2]])
    model.valid_payload.return_value = False
    with pytest.raises(ReplanRequired, match="rejected"):
        timed_path(model, np.array([[.1], [.2]]), ([1.], [1.]), .31, None)
    samples, opening = model.valid_payload.call_args.args
    assert opening == .31
    assert np.max(np.abs(np.diff(samples[:, 0]))) <= .010001
    model.valid_horizon.assert_not_called()


def test_reverse_failure_can_only_fall_back_before_motion(monkeypatch):
    """Allow geometric fallback but never replay a lift after partial execution."""
    from visual_grasping.planning_execution import carry

    planner, executor = Mock(), Mock()
    executor.measure.return_value = .04
    prepare = Mock(side_effect=NoPlan("obstructed"))
    monkeypatch.setattr(carry, "plan_retreat", prepare)
    report = dict(tracking={})
    carry.pickup(planner, executor, routes(), 0., {}, report)
    assert report["retreat_rejection"] == "obstructed"
    assert report["selected_lift"]["mode"] == "vertical"
    executor.move.assert_called_once()
    executor.move.reset_mock()
    prepare.side_effect = None
    prepare.return_value = "reverse", None, dict(mode="reverse_insertion")
    executor.move.side_effect = RuntimeError("action aborted")
    with pytest.raises(RuntimeError, match="aborted"):
        carry.pickup(planner, executor, routes(), 0., {}, dict(tracking={}))
    executor.move.assert_called_once_with("reverse")
