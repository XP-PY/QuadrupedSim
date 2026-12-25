"""Verify the full-open approach and the closing sweep of the simulated tool."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from moveit_msgs.msg import RobotState
from sensor_msgs.msg import JointState

from visual_grasping.interfaces import GraspCandidate
from visual_grasping.planning_execution import planner as planning
from visual_grasping.planning_execution.candidate_checks import grasp_options
from visual_grasping.planning_execution.executor import RosActions
from visual_grasping.planning_execution.preset_refinement import ContactCheck
from visual_grasping.tool_geometry import gap_for_position


@pytest.fixture
def tool():
    """Use a linear jaw model to make the commanded separation easy to inspect."""
    return dict(min_gap_m=0., max_gap_m=.120, finger_width_m=.01, finger_span_m=.02,
                finger_depth_m=.04, finger_sweep_center_m=np.zeros(3), mount_tcp_m=np.zeros(3),
                palm_size_m=np.ones(3) * .02, palm_center_m=np.zeros(3))


@pytest.mark.parametrize("source", ["preset", "graspgenx", "anygrasp"])
def test_suggested_width_never_sets_approach_gap(tool, source):
    """Preserve the candidate's metadata while checking the full opening."""
    tcp = np.eye(4)
    tcp[2, 3] = .12
    candidate = GraspCandidate(tcp, "base", 7, .95, .05, source, .07)
    obs = SimpleNamespace(planning_frame="base", stamp_ns=7)
    config = dict(overhead_preference_weight=0., approach_m=.07,
                  finger_support_clearance_m=.003, support_z_m=0.)
    (_, selected, opening, _), = grasp_options([candidate], np.zeros(3), obs, tool, config)
    assert selected.opening_m == .05
    assert opening == tool["max_gap_m"]


def test_cad_sweep_uses_wide_pads(tool):
    """Check for a CAD obstruction that only overlaps a fully open finger."""
    check = ContactCheck.__new__(ContactCheck)
    check.tool = tool
    check.object_from_planning = np.eye(4)
    check.intersects = Mock(side_effect=[False, True])
    candidate = GraspCandidate(np.eye(4), "base", 1, .9, .05, "preset", .07)
    assert not check.feasible(candidate)
    assert check.intersects.call_args.args[1][0] == pytest.approx(-.065)


def test_close_starts_at_full_opening_and_stops_on_contact(tool):
    """Advance in bounded increments from full opening, then preload on contact."""
    actions = RosActions.__new__(RosActions)
    actions.tool = tool
    actions.minimum, actions.maximum = 0., .12
    actions.grip = Mock(side_effect=lambda gap: max(gap, .079))
    state = RobotState(joint_state=JointState(name=["left_finger_joint"], position=[0.]))
    assert actions.require_open(state) == .12
    state.joint_state.position[0] = .02
    with pytest.raises(RuntimeError, match="fully open"):
        actions.require_open(state)
    actions.grip.assert_not_called()
    assert actions.close() == .079
    requests = [c.args[0] for c in actions.grip.call_args_list]
    assert requests[0] == pytest.approx(.112)
    assert requests[-1] == pytest.approx(.070)
    assert all(a > b for a, b in zip(requests, requests[1:]))


@pytest.mark.parametrize("blocked", [False, True])
def test_closure_samples_the_whole_gap_and_rejects_obstacles(monkeypatch, tool, blocked):
    """Restore target contact permissions and reject an intermediate obstacle."""
    planner = planning.MoveItPlanner.__new__(planning.MoveItPlanner)
    planner.tool = tool
    planner.node, planner.validity = Mock(), Mock()
    planner.finger_contact, planner._record = Mock(), Mock()
    state = RobotState(joint_state=JointState(name=["joint1", "left_finger_joint"], position=[.3, 0.]))
    gaps = []

    def validity(node, client, request):
        """Simulate an obstacle at 88 mm, leaving both stroke endpoints free."""
        assert planner.finger_contact.call_args.args == (True,)
        angle, q = request.robot_state.joint_state.position
        assert angle == .3
        gap = gap_for_position(tool, q)
        gaps.append(gap)
        return SimpleNamespace(valid=not (blocked and abs(gap - .088) < .001), contacts=[])

    monkeypatch.setattr(planning, "service", validity)
    if blocked:
        with pytest.raises(planning.NoPlan, match="88.0 mm"):
            planner.check_closure(state, preflight=False)
        planner.finger_contact.assert_called_with(False)
        planner._record.assert_called_once_with("closure", "validity", False)
    else:
        planner.check_closure(state, preflight=True)
        assert gaps[0] == .12 and gaps[-1] == 0.
        assert np.abs(np.diff(gaps)).max() <= .002001
    assert state.joint_state.position[1] == 0.
