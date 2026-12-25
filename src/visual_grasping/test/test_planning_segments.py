"""Check the path policy and recoverable failure boundary without a ROS graph."""

from types import SimpleNamespace
from unittest.mock import Mock
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from moveit_msgs.msg import MoveItErrorCodes, PlanningScene, RobotState
import numpy as np
import pytest
from sensor_msgs.msg import JointState

from visual_grasping.configuration import load_config
from visual_grasping.pick_place import static_geometry
from visual_grasping.planning_execution import planner as planning
from visual_grasping.planning_execution import ros_calls


@pytest.fixture
def motion():
    """Build a minimal planner with a measured start and one bounded joint."""
    planner = planning.MoveItPlanner.__new__(planning.MoveItPlanner)
    planner.report = {"stage": "approach", "planning_attempts": 2}
    planner.mark_candidate(12, None)
    planner.mode = "hybrid"
    planner.scale = .22
    planner.node = planner.move_group = planner.cartesian = None
    planner.ik = planner.validity = Mock()
    planner.frame = "base"
    planner.flange_from_tcp = np.eye(4)
    start = RobotState(joint_state=JointState(name=["joint1"], position=[0.]))
    path = SimpleNamespace(joint_names=["joint1"], points=[SimpleNamespace(positions=[.5])])
    return planner, start, path


@pytest.mark.parametrize("pedestal", [False, True])
def test_mount_collision_geometry(motion, monkeypatch, pedestal):
    """Allow base contact only with the actual mounting surface in each layout."""
    planner, _, _ = motion
    scene = ET.fromstring('<mujoco><worldbody><geom name="tabletop" size="0.45 0.35 0.02"/></worldbody></mujoco>')
    if pedestal:
        ET.SubElement(scene.find("worldbody"), "geom", name="arm_pedestal",
                      size="0.08 0.1 0.375", pos="0 0 -0.375")
    planner.get_service = Mock()
    planner.apply = Mock()
    monkeypatch.setattr(planning, "service", Mock(return_value=SimpleNamespace(scene=PlanningScene())))
    planner.setup_scene(static_geometry(scene, planner.frame))
    objects = {obj.id: obj for obj in planner.apply.call_args.kwargs["objects"]}
    assert "tabletop" in objects
    assert ("arm_pedestal" in objects) == pedestal
    if pedestal:
        stand = objects["arm_pedestal"]
        np.testing.assert_allclose(stand.primitives[0].dimensions, [0.16, 0.20, 0.75])
        assert stand.pose.position.z == -0.375
    matrix = planner.collision_defaults
    base = matrix.entry_names.index("base_link")
    allowed = {name for name, flag in zip(matrix.entry_names, matrix.entry_values[base].enabled) if flag}
    assert allowed == {"arm_pedestal" if pedestal else "tabletop"}


@pytest.mark.parametrize("preflight", [False, True])
@pytest.mark.parametrize("name", ["pregrasp", "descent", "lift", "transfer", "place", "retract"])
def test_policy(motion, name, preflight):
    """Route both screening and measured plans through one explicit segment policy."""
    planner, start, path = motion
    planner.pose_to = Mock(return_value=path)
    planner.straight_to = Mock(return_value=path)
    assert planner.segment(name, np.eye(4), start, preflight=preflight) is path
    free = name in ("pregrasp", "transfer")
    assert planner.pose_to.call_count == int(free)
    assert planner.straight_to.call_count == int(not free)
    row, = planner.report["planning"]
    assert row["preflight"] == preflight and row["segment"] == name
    assert row["index"] == 12 and row["success"]


def test_legacy_dispatch(motion):
    """Retain the original open-loop pregrasp and tracked Cartesian paths."""
    planner, start, path = motion
    planner.mode = "legacy"
    planner.pose_to = Mock(return_value=path)
    planner.straight_to = Mock(return_value=path)
    planner.segment("pregrasp", np.eye(4), start, tracked=False)
    planner.segment("pregrasp", np.eye(4), start)
    planner.segment("transfer", np.eye(4), start)
    assert planner.pose_to.call_count == 1 and planner.straight_to.call_count == 2


def test_monitored_ompl_scaling_and_sweep(monkeypatch, motion):
    """Reject a large excursion before the trajectory can reach the executor."""
    planner, start, path = motion
    path.points[0].positions = [3.2]
    request = Mock(return_value=SimpleNamespace(
        planned_trajectory=SimpleNamespace(joint_trajectory=path),
        error_code=MoveItErrorCodes(val=1),
    ))
    monkeypatch.setattr(planning, "action", request)
    solution = RobotState(joint_state=JointState(name=list(planning.JOINTS), position=[.1] * 6))
    ik = Mock(return_value=SimpleNamespace(error_code=MoveItErrorCodes(val=1), solution=solution))
    monkeypatch.setattr(planning, "service", ik)
    with pytest.raises(planning.NoPlan, match="sweep"):
        planner.segment("pregrasp", np.eye(4), start, scale=.11)
    goal = request.call_args.args[2]
    seed = ik.call_args.args[2].ik_request
    assert seed.avoid_collisions and seed.robot_state == start
    assert [j.position for j in goal.request.goal_constraints[0].joint_constraints] == [.1] * 6
    assert goal.request.pipeline_id == "ompl" and goal.planning_options.plan_only
    assert goal.request.max_velocity_scaling_factor == goal.request.max_acceleration_scaling_factor == .11
    assert planner.scale == .22
    row, = planner.report["planning"]
    assert row["joint"] == "joint1" and row["sweep_deg"] > 180


def test_partial_probe(monkeypatch, motion):
    """Report contacts and distinguish an IK sample from the requested trajectory."""
    planner, start, path = motion
    contact = SimpleNamespace(contact_body_1="Link6", contact_body_2="bin")
    call = Mock(side_effect=[
        SimpleNamespace(fraction=.25, solution=SimpleNamespace(joint_trajectory=path),
                        error_code=MoveItErrorCodes(val=1)),
        SimpleNamespace(valid=True, contacts=[]),
        SimpleNamespace(error_code=MoveItErrorCodes(val=1), solution=start),
        SimpleNamespace(valid=False, contacts=[contact]),
    ])
    monkeypatch.setattr(planning, "service", call)
    with pytest.raises(planning.NoPlan, match="25.0%"):
        planner.segment("lift", np.eye(4), start)
    row, = planner.report["planning"]
    assert call.call_args_list[0].args[2].avoid_collisions
    assert row["fraction"] == .25 and row["start"]["valid"]
    assert row["goal_probe"]["contacts"] == [("Link6", "bin")]


@pytest.mark.parametrize("code", [-6, -21, -25, -7, -22])
def test_non_geometric_failure_stops(code):
    """Prevent timeouts, missing transforms and transport errors from selecting a new row."""
    with pytest.raises(RuntimeError) as caught:
        planning.check_result(code, "failed")
    assert not isinstance(caught.value, planning.NoPlan)


def test_move_group_abort_is_only_unwrapped_for_planning(monkeypatch):
    """Preserve geometric result codes without relaxing the execution action policy."""
    handle = Mock(accepted=True)
    result = SimpleNamespace(error_code=MoveItErrorCodes(val=MoveItErrorCodes.GOAL_IN_COLLISION))
    aborted = SimpleNamespace(status=GoalStatus.STATUS_ABORTED, result=result)
    cancelled = SimpleNamespace(status=GoalStatus.STATUS_CANCELED, result=result)
    monkeypatch.setattr(ros_calls, "wait", Mock(side_effect=[handle, aborted, handle, aborted,
                                                            handle, cancelled]))
    assert ros_calls.action(None, Mock(), None, planning_only=True) is result
    with pytest.raises(RuntimeError, match="status"):
        ros_calls.action(None, Mock(), None)
    with pytest.raises(RuntimeError, match="status"):
        ros_calls.action(None, Mock(), None, planning_only=True)


def test_no_collision_free_ik_never_sends_unfiltered_goal(monkeypatch, motion):
    """Keep the diagnostic branch isolated even if a collision-free goal is missing."""
    planner, start, _ = motion
    send = Mock()
    monkeypatch.setattr(planning, "action", send)
    failure = SimpleNamespace(error_code=MoveItErrorCodes(val=MoveItErrorCodes.NO_IK_SOLUTION))
    diagnostic = SimpleNamespace(error_code=MoveItErrorCodes(val=1), solution=start)
    valid = SimpleNamespace(valid=True, contacts=[])
    call = Mock(side_effect=[failure, valid, diagnostic, valid])
    monkeypatch.setattr(planning, "service", call)
    with pytest.raises(planning.NoPlan):
        planner.segment("transfer", np.eye(4), start)
    assert call.call_args_list[0].args[2].ik_request.avoid_collisions
    assert not call.call_args_list[2].args[2].ik_request.avoid_collisions
    send.assert_not_called()
    row, = planner.report["planning"]
    assert row["code"] == -31 and row["goal_probe"]["valid"] and not row["success"]


def test_invalid_mode(tmp_path):
    """Reject unknown policies before starting a motion server."""
    config = tmp_path / "invalid.yaml"
    config.write_text("moveit: {path_mode: unknown}\n", encoding="utf-8")
    with pytest.raises(ValueError, match="path_mode"):
        load_config(config)


def test_sampling_uses_joint_order_and_covers_the_start(motion):
    """Check every step of the travel, even if MoveIt sends only an endpoint."""
    from visual_grasping.planning_execution.path import joint_path

    _, start, trajectory = motion
    path = joint_path(start, trajectory, ["joint1"])
    np.testing.assert_allclose(path[:, 0], np.linspace(0., .5, 21))


def test_path_metrics_prefer_clear_visible_nonsingular_motion():
    """Check the direction of all five soft preferences independently."""
    from visual_grasping.planning_execution.path import path_metrics

    def score(self_gap=.02, world=.02, visibility=1., condition=1., turn=.1):
        """Score two vertices with one optional constraint at the second vertex."""
        return path_metrics([[.02, .02, 1.], [self_gap, world, visibility]],
                            [np.eye(2), np.diag([condition, 1.])],
                            np.array([[0.], [turn]]), .015)["score"]

    assert score() > max(score(.001), score(world=.003), score(visibility=0.),
                         score(condition=100), score(turn=2.))
    assert score() == score(.08)


def test_path_comparison_budget_starts_at_first_success(motion, monkeypatch):
    """Allow normal search before the first success and keep refinements as fallback."""
    from visual_grasping.planning_execution.path import PathRanking

    planner, state, trajectory = motion
    config = {"preset": {"ranking": {"candidates": 3, "extra_attempts": 1}}}
    ranking = PathRanking(planner, config, None, object(), {})
    monkeypatch.setattr(ranking, "metrics", lambda *args: {"score": .5})
    assert all(ranking.allow(None) for _ in range(8))
    assert not ranking.consider(1, None, "first", state, (trajectory, trajectory))
    assert not ranking.allow({"lateral_m": .003})
    assert ranking.allow(None)
    assert ranking.consider(2, None, "second", state, (trajectory, trajectory))
    assert not ranking.allow(None)
    assert ranking.best == "first"
    assert [row["selected"] for row in ranking.rows] == [True, False]
