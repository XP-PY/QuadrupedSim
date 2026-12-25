"""Exercise single-goal grasp planning, Tool 0 commands and flexible release."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from visual_grasping.pick_place import plan_pick
from visual_grasping.planning_execution.candidate_checks import lowest_finger_z
from visual_grasping.planning_execution.carry import CarryRoute, flexible_delivery, release_transform
from visual_grasping.planning_execution import goal_path
from visual_grasping.planning_execution.goal_path import check_direction
from visual_grasping.planning_execution.planner import NoPlan, nearest_winding, translated
from visual_grasping.planning_execution.control_strategies.mpc import ReplanRequired
from visual_grasping.planning_execution.pose_command import SimulationServoP, command_tcp, flange_command
from visual_grasping.tool_geometry import pad_center


@pytest.mark.parametrize("reason", ["validated", "start_changed", "target_changed", "path_invalid"])
def test_recheck_before_reusing_travel(monkeypatch, reason):
    """Use the selected joint path only when its start, goal and open sweep remain valid."""
    names = ["joint1", "joint2", "left_finger_joint"]
    prior = SimpleNamespace(joint_state=SimpleNamespace(name=names, position=[0., 0., .01]))
    error = .002 if reason == "start_changed" else .0001
    live = SimpleNamespace(joint_state=SimpleNamespace(name=names, position=[error, 0., .01]))
    plan = SimpleNamespace(joint_names=names[:2], points=[SimpleNamespace(positions=[.1, .06])])
    ctx = SimpleNamespace(report={"candidate": {"index": 19}}, preflight_start=prior,
                          initial_plan=(plan, None, None), executor=Mock(), planner=Mock(flange_from_tcp=np.eye(4)))
    feedback = Mock(log={})
    feedback.aligned.return_value = reason != "target_changed"
    model = Mock()
    model.names.return_value = names[:2]
    model.forward.return_value = np.eye(4)[None]
    model.valid_horizon.return_value = reason != "path_invalid"
    monkeypatch.setattr(goal_path, "service", Mock())
    monkeypatch.setattr(goal_path, "serialize_message", Mock(return_value=b"current"))
    result = goal_path.reusable_grasp(ctx, feedback, model, live, np.eye(4))
    check, = feedback.log["preflight_checks"]
    assert check["reason"] == reason
    assert result is (plan if reason == "validated" else None)
    if reason in ("validated", "path_invalid"):
        model.snapshot.assert_called_once_with(b"current")
        joints, opening, delta = model.valid_horizon.call_args.args
        assert opening == .01 and np.abs(np.diff(joints, axis=0)).max() <= .010001
        np.testing.assert_allclose(joints[[0, -1]], [[error, 0.], [.1, .06]])
        np.testing.assert_allclose(delta, np.eye(4))
    else:
        model.valid_horizon.assert_not_called()


def test_only_final_tcp_is_a_goal(monkeypatch):
    """A failed independent standoff IK cannot veto a collision-checked direct grasp."""
    planner = Mock()
    planner.goal_options = {"approach_scale": .15}
    carry = Mock()
    monkeypatch.setattr("visual_grasping.pick_place.check_carry", carry)
    goal = translated([.67, 0., .02])
    path, insertion, route = plan_pick(planner, "start", SimpleNamespace(pose=goal), None,
                                      "target", [], center_m=None, size_m=None, tracked=True)
    planner.segment.assert_called_once_with("grasp", goal, "start", preflight=True, scale=.15)
    assert path is planner.segment.return_value and insertion is None and route is carry.return_value


def test_terminal_direction_rejects_lateral_entry():
    """A path ending at the right pose must also respect the approach axis."""
    poses = np.array([translated([0., 0., z]) for z in (-.024, -.012, -.003, 0.)])
    check_direction(poses, np.eye(4), .025)
    poses[-2, 0, 3] = .005
    with pytest.raises(NoPlan, match="laterally"):
        check_direction(poses, np.eye(4), .025)


@pytest.mark.parametrize("tilt", [0., 3., 32., 89., 120., 179.])
def test_linkage_extremum_matches_full_stroke(tilt):
    """Compare the closed-form clearance with a dense independent opening sweep."""
    tool = dict(finger_width_m=.0195, finger_span_m=.04, finger_depth_m=.065,
                min_gap_m=0., max_gap_m=.120, mount_tcp_m=np.array([0., 0., .295]),
                finger_sweep_center_m=np.array([0., 0., .2794]),
                link_radius_m=.065, open_angle_rad=.966807727)
    pose = translated([0., 0., .031])
    pose[:3, :3] = Rotation.from_euler("xy", [177, tilt], degrees=True).as_matrix()
    samples = []
    for gap in np.linspace(0., .12, 1201):
        center = pad_center(tool, gap) - tool["mount_tcp_m"]
        extent = abs(pose[2, :3]) @ np.array([gap / 2 + .0195, .02, .0325])
        samples.append(pose[2, 3] + pose[2, :3] @ center - extent)
    assert lowest_finger_z(pose, .12, tool) == pytest.approx(min(samples), abs=1e-7)


def test_servo_wire_crosses_wrap_and_preserves_tool_transform():
    """Never apply the 295 mm gripper offset twice when switching to Tool 0."""
    offset = translated([0., 0., .295])
    flange = translated([.27, .12, .4])
    flange[:3, :3] = Rotation.from_euler("xyz", [30, 10, -179], degrees=True).as_matrix()
    pose = flange_command(flange @ offset, offset, [30, 10, 179])
    np.testing.assert_allclose(pose, [270, 120, 400, 30, 10, 181])
    np.testing.assert_allclose(command_tcp(pose, offset), flange @ offset, atol=1e-9)


def test_pose_command_reaches_only_the_servop_sdk_method():
    """Use the real dashboard dispatch with a mock API and no robot connection."""
    from dobot_nova5_moveit.teleoperation.dashboard import Dashboard, SERVO_P_PERIOD

    dashboard = Dashboard.__new__(Dashboard)
    dashboard.owned, dashboard.stop_pending = True, False
    dashboard._api = Mock()
    command = flange_command(translated([.12, -.2, .645]), translated([0., 0., .295]), np.zeros(3))
    dashboard.move_pose(command)
    dashboard._api.ServoP.assert_called_once_with(120., -200., 350., 0., 0., 0., t=SERVO_P_PERIOD)
    dashboard._api.ServoJ.assert_not_called()


@pytest.mark.parametrize("key,value", [
    ("direct_grasp", "false"), ("flexible_placement", 1), ("command_space", "auto"),
    ("terminal_distance_m", .07), ("placement_radius_m", .1),
    ("reuse_preflight", "true"), ("fixed_target", 1), ("approach_ranking", {"wrist_travel_weight": 1.}),
])
def test_single_goal_settings(key, value):
    """Reject unexpected command spaces, ambiguous switches and invalid geometry."""
    from visual_grasping.configuration import select_strategy

    with pytest.raises(ValueError):
        select_strategy(dict(target_tracker="foundationpose", ik_interp_mpc={key: value}), "ik_interp_mpc")


def test_simulated_servo_uses_measured_seed_and_rejects_branch_switch():
    """Recover an absolute command from measurements and forbid a different joint branch."""
    import casadi as cs

    q = cs.SX.sym("q", 6)
    transform = cs.SX.eye(4)
    transform[:3, 3] = q[:3]
    # A full-rank six-axis test fixture keeps the IK branch locally unique.
    x, y, z = cs.vertsplit(q[3:])
    cx, cy, cz = cs.cos(x), cs.cos(y), cs.cos(z)
    sx, sy, sz = cs.sin(x), cs.sin(y), cs.sin(z)
    transform[:3, :3] = cs.vertcat(
        cs.horzcat(cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx),
        cs.horzcat(sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx),
        cs.horzcat(-sy, cy * sx, cy * cx))
    tcp = cs.Function("simple_tcp", [q], [transform])
    backend = SimulationServoP(tcp, np.eye(4), [(-6.28, 6.28)] * 6)
    planned = np.array([.005, 0., 0., 0., 0., .01])
    pose, actual = backend.checked_step(planned, np.zeros(6))
    np.testing.assert_allclose(actual, planned, atol=1e-6)
    assert pose[0] == 5.
    planned[5] -= 2 * np.pi
    with pytest.raises(ReplanRequired, match="branch"):
        backend.checked_step(planned, np.zeros(6))


def test_equivalent_joint_angles_remain_bounded():
    """Take a short winding only if it stays inside the actual joint limits."""
    assert nearest_winding(5.9, -.3, (-6.28, 6.28)) == pytest.approx(5.9 - 2*np.pi)
    assert nearest_winding(3., -3., (-3.14, 3.14)) == 3.
    with pytest.raises(NoPlan):
        nearest_winding(3.5, 0., (-2., 2.))
    with pytest.raises(NoPlan, match="Non-finite"):
        nearest_winding(float("nan"), 0., (-2., 2.))


def test_release_turn_preserves_center_and_rotates_offset():
    """Rotate an eccentric grasp around the object instead of around its TCP."""
    pose = translated([.71, .04, .05])
    change = release_transform(np.array([.7, .04]), np.array([.4, .1]), -90.)
    np.testing.assert_allclose((change @ pose)[:3, 3], [.4, .09, .05])


def test_flexible_delivery_checks_both_segments():
    """When nominal IK fails, validate an alternative descent before any motion."""
    planner = Mock()
    center = np.array([.7, -.2])
    route = CarryRoute((), translated([*center, .2]), translated([*center, .02]), True)
    state = SimpleNamespace(joint_state=SimpleNamespace(name=["joint1"], position=[0.]))
    planner.endpoint.return_value = state

    def segment(name, goal, start, preflight):
        """Allow only negative yaw transfers and matching release checks."""
        assert preflight
        if goal[1, 0] >= 0.:
            raise NoPlan("Unreachable")
        return SimpleNamespace(joint_names=["joint1"], points=[SimpleNamespace(positions=[.01])])

    planner.segment.side_effect = segment
    report = {}
    _, high, low = flexible_delivery(planner, state, route, center, .015, .01, report)
    assert report["release_yaw_deg"] == -30
    np.testing.assert_allclose(low[:2, 3], center)
    np.testing.assert_allclose(high[:3, :3], low[:3, :3])
    assert any(call.args[0] == "place" for call in planner.segment.call_args_list)
    planner.segment.side_effect = RuntimeError("disconnected")
    with pytest.raises(RuntimeError, match="disconnected"):
        flexible_delivery(planner, state, route, center, .015, .01, {})
