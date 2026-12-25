"""Regression tests for motion correction, controller selection, and preset fallback."""

from contextlib import nullcontext
from pathlib import Path
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from visual_grasping.configuration import STRATEGIES, load_interactive, select_strategy
from visual_grasping.interfaces import GraspCandidate
from visual_grasping.perception.target_tracking import TargetPose, TrackingStatus
from visual_grasping.planning_execution.control_strategies import (
    CONTROLLERS, Approach, staged_closed_loop, visual_servoing,
)
from visual_grasping.planning_execution.control_strategies.feedback import Feedback, PauseApproach, Pick
from visual_grasping.planning_execution.control_strategies.visual_servoing import ServoLoop, velocity
from visual_grasping.planning_execution.path import PathRanking
from visual_grasping.planning_execution.planner import NoPlan
from visual_grasping.planning_execution.preset_refinement import ContactCheck, adjusted, pick_options


SESSION = Path(__file__).resolve().parents[1] / "config/interactive.yaml"


@pytest.mark.parametrize("route", ("preset", "point2pose"))
@pytest.mark.parametrize("strategy", STRATEGIES)
def test_route_and_controller_are_independent(route, strategy):
    """Changing the controller must not alter the selected generator or mesh policy."""
    session = load_interactive(SESSION, route=route, scene="stock", strategy=strategy)
    pipeline = session["pipeline"]
    assert strategy == pipeline["control_strategy"] and strategy in CONTROLLERS
    assert pipeline["grasp_generator"] == ("preset" if route == "preset" else "graspgenx")
    assert all(("mesh" in obj) == (route == "preset") for obj in session["targets"])


def test_closed_loop_requires_tracker():
    """Reject feedback controllers before attempting to move without a tracker."""
    for name in set(STRATEGIES) - {"open_loop"}:
        with pytest.raises(ValueError, match="requires a target tracker"):
            select_strategy({"target_tracker": "none"}, name)


def test_full_servoing_rejects_a_planned_handoff():
    """Prevent a copied hybrid configuration from silently changing the endpoint."""
    config = dict(target_tracker="foundationpose", planning_frame="dummy_link",
                  full_servoing={"handoff_m": 0.045})
    with pytest.raises(ValueError, match="handoff_m"):
        select_strategy(config, "full_servoing")


@pytest.mark.parametrize("strategy, remaining", [
    ("hybrid_servoing", 0.045), ("full_servoing", 0.0), ("visual_servoing", 0.045),
])
def test_servo_execution_boundaries(monkeypatch, strategy, remaining):
    """Verify which moves reach the action controller before the gripper closes."""
    grasp = np.eye(4)
    grasp[:3, :3] = Rotation.from_euler("x", 60, degrees=True).as_matrix()
    grasp[:3, 3] = [0.3, 0.1, 0.2]
    pregrasp = grasp.copy()
    pregrasp[:3, 3] -= 0.07 * grasp[:3, 2]
    endpoint = grasp.copy()
    endpoint[:3, 3] -= remaining * grasp[:3, 2]
    pick = Mock(pregrasp=pregrasp, candidate=SimpleNamespace(pose=grasp, stamp_ns=2))
    limits = dict(max_replans=0, timeout_s=1.0)
    if remaining:
        limits["handoff_m"] = remaining
    feedback = Mock(log={}, limits=limits)
    feedback.stationary.return_value = feedback.sample.return_value = pick
    feedback.aligned.side_effect = np.allclose
    ctx = Mock(config={"control_strategy": strategy})
    ctx.complete.side_effect = lambda fb, current: Approach.complete(ctx, fb, current)
    ctx.measured_tcp.side_effect = [pregrasp, pregrasp, endpoint, endpoint, endpoint, endpoint]
    ctx.planner.segment.return_value = "travel"
    ctx.finish.return_value = ("insertion" if remaining else None, "carry")
    loop = Mock()
    loop.active.return_value = nullcontext()
    monkeypatch.setattr(visual_servoing, "ServoLoop", lambda *args: loop)
    assert CONTROLLERS[strategy](ctx, feedback) == (pick, "carry")
    planned = ["travel"] if strategy == "visual_servoing" else []
    if remaining:
        planned.append("insertion")
    assert [call.args[0] for call in ctx.executor.move.call_args_list] == planned
    assert [call.args[2] for call in loop.target.call_args_list] == ["travel"] * 2 + ["insertion"] * 2
    np.testing.assert_allclose(loop.target.call_args.args[1], endpoint)
    assert feedback.log["handoff_mm" if remaining else "servo_endpoint_mm"] == remaining * 1000
    feedback.tracker.finish.assert_called_once()


def test_full_servoing_rechecks_arm_after_stopping():
    """Do not release the tracker or close if the arm drifts during preflight."""
    ctx = Mock(config={"control_strategy": "full_servoing"})
    ctx.finish.return_value = (None, "carry")
    feedback = Mock()
    feedback.aligned.side_effect = [True, False]
    assert Approach.complete(ctx, feedback, Mock()) is None
    feedback.tracker.finish.assert_not_called()
    ctx.executor.move.assert_not_called()


def test_servo_twist_is_spatial_and_bounded():
    """Command in planning axes and saturate both velocity norms independently."""
    current = np.eye(4)
    current[:3, :3] = Rotation.from_euler("x", 90, degrees=True).as_matrix()
    goal = current.copy()
    goal[:3, 3] = [0, 1, 0]
    goal[:3, :3] = Rotation.from_euler("z", 1.0).as_matrix() @ current[:3, :3]
    params = dict(linear_gain=3, angular_gain=3, max_speed_m_s=0.1, max_angular_speed_rad_s=0.5)
    linear, angular = velocity(current, goal, params)
    np.testing.assert_allclose(linear, [0, 0.1, 0], atol=1e-9)
    np.testing.assert_allclose(angular, [0, 0, 0.5], atol=1e-9)
    np.testing.assert_allclose(velocity(goal, goal, params), np.zeros((2, 3)), atol=1e-9)


def test_refined_pick_stays_object_relative():
    """The selected local offset must follow the object and leave the library untouched."""
    tcp = np.eye(4)
    tcp[:3, :3] = Rotation.from_euler("z", 90, degrees=True).as_matrix()
    grasp = GraspCandidate(tcp, "base", 10, 0.8, 0.07, "preset", 0.07)
    result = adjusted(grasp, {"lateral_m": 0.003}, {"min_gap_m": 0.01, "max_gap_m": 0.074})
    np.testing.assert_allclose(grasp.pose[:3, 3], 0)
    np.testing.assert_allclose(result.pose[:3, 3], [-0.003, 0, 0], atol=1e-9)
    motion = np.eye(4)
    motion[:3, :3] = Rotation.from_euler("z", 90, degrees=True).as_matrix()
    motion[1, 3] = 0.02
    pick = Pick(result, np.eye(4), np.zeros(3), np.ones(3))
    moved = pick.moved(motion, 20)
    np.testing.assert_allclose(moved.candidate.pose[:3, 3], [0, 0.017, 0], atol=1e-9)


def test_axial_contacts_rotate_about_object_origin():
    """Reject a grip that loses contact after the CAD spins under an off-axis TCP."""
    check = Mock(object_from_planning=np.eye(4), check_axial_contacts=True)
    check._feasible_at.side_effect = [True, True, False]
    pose = np.eye(4)
    pose[:3, 3] = [.005, 0., .02]
    grasp = SimpleNamespace(pose=pose, approach_m=.025)
    assert not ContactCheck.feasible(check, grasp)
    tested = [call.args[0][:3, 3] for call in check._feasible_at.call_args_list]
    np.testing.assert_allclose(tested, [[.005, 0., .02], [0., .005, .02], [-.005, 0., .02]], atol=1e-12)


def test_axial_switch_requires_boolean():
    """Do not interpret a quoted false value as permission to ignore rotation."""
    config = dict(target_tracker="foundationpose", ik_interp_mpc={"auto_axial_tracking": "false"})
    with pytest.raises(ValueError, match="auto_axial_tracking"):
        select_strategy(config, "ik_interp_mpc")


def test_originals_precede_all_signed_offsets(monkeypatch):
    """Exercise late rotations and approach changes beyond the former 96 attempts."""
    import visual_grasping.planning_execution.preset_refinement as refinement

    def fake_check(*args):
        """Return the CAD checker interface with unobstructed contacts."""
        return SimpleNamespace(feasible=lambda grasp: True)

    monkeypatch.setattr(refinement, "ContactCheck", fake_check)
    pose = np.eye(4)
    pose[2, 3] = 0.1
    candidates = [GraspCandidate(pose, "base", 1, score, 0.07, "preset", 0.07)
                  for score in (0.2, 0.9) * 12]
    tool = dict(min_gap_m=0.01, max_gap_m=0.074, finger_width_m=0.01, finger_span_m=0.02,
                finger_depth_m=0.06, finger_sweep_center_m=np.zeros(3), mount_tcp_m=np.zeros(3))
    params = dict(enabled=True, insertion_m=0.005, lateral_m=0.003,
                  yaw_deg=5, approach_delta_m=0.01)
    config = dict(support_z_m=0, preset_refinement=params, preset_mesh={}, preset_seed=object())
    obs = SimpleNamespace(planning_frame="base", stamp_ns=1)
    report = {}
    choices = list(pick_options(candidates, np.zeros(3), obs, tool, config, None, [], report))
    assert all(gap == tool["max_gap_m"] and grasp.opening_m == .07 for _, grasp, gap, _, _ in choices)
    actual = [(i, change) for i, _, _, _, change in choices]
    assert actual[:24] == [(i, None) for i in range(1, 25)]
    changes = [{"insertion_m": .005}, {"insertion_m": -.005}, {"lateral_m": .003},
               {"lateral_m": -.003}, {"yaw_deg": 5}, {"yaw_deg": -5},
               {"approach_delta_m": .01}, {"approach_delta_m": -.01}]
    assert actual[24:] == [(i, change) for change in changes for i in range(1, 25)]
    assert report["refinement"]["attempts"] == 192
    report = {}
    ranking = PathRanking(None, config, obs, None, report)
    options = pick_options(candidates, np.zeros(3), obs, tool, config, None, [], report, ranking=ranking)
    ranking.best = next(options)
    assert len(list(options)) == 23
    assert "refinement" not in report


def test_direct_refinement_uses_actual_guide(monkeypatch):
    """Check the same terminal sweep on the nominal and refined candidate."""
    import visual_grasping.planning_execution.preset_refinement as refinement

    check = Mock()
    check.feasible.return_value = True
    monkeypatch.setattr(refinement, "ContactCheck", Mock(return_value=check))
    pose = np.eye(4)
    pose[2, 3] = .1
    candidate = GraspCandidate(pose, "base", 1, 1., .07, "preset", .07)
    tool = dict(min_gap_m=.01, max_gap_m=.074, finger_width_m=.01, finger_span_m=.02,
                finger_depth_m=.06, finger_sweep_center_m=np.zeros(3), mount_tcp_m=np.zeros(3))
    config = dict(support_z_m=0, control_strategy="ik_interp_mpc", preset_seed=object(), preset_mesh={},
                  ik_interp_mpc=dict(direct_grasp=True, terminal_distance_m=.025),
                  preset_refinement=dict(enabled=True, insertion_m=.005, lateral_m=0., yaw_deg=0.,
                                         approach_delta_m=.01))
    obs = SimpleNamespace(planning_frame="base", stamp_ns=1)
    rows = list(pick_options([candidate], np.zeros(3), obs, tool, config, None, [], {}))
    assert len(rows) == check.feasible.call_count == 3
    for (_, grasp, _, start, _), call in zip(rows, check.feasible.call_args_list):
        assert grasp is call.args[0] and grasp.approach_m == .025
        assert grasp.pose[2, 3] - start[2, 3] == pytest.approx(.025)
    assert candidate.approach_m == .07


@pytest.mark.parametrize("phase, expected_after", [("moving", 910_000_000), ("verify", 1_000_000_000)])
def test_missing_camera_frame_pauses_without_changing_the_reference(phase, expected_after):
    """An image timeout must stop motion and preserve the last tracking timestamp."""
    def capture(frame, after, timeout):
        """Simulate an RGB-D stream that stops just after tracking starts."""
        assert frame == "base" and after == pytest.approx(expected_after, abs=1)
        assert timeout == (0.35 if phase == "moving" else 4.0)
        raise TimeoutError("Frame missing.")

    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000))
    camera = SimpleNamespace(node=SimpleNamespace(get_clock=lambda: clock), capture=capture)
    seed = SimpleNamespace(frame="base", stamp_ns=100)
    tracker = SimpleNamespace(last_status=TrackingStatus("initialized"))
    limits = {"max_frame_age_s": 0.35, "recovery_timeout_s": 4.0}
    feedback = Feedback(tracker, camera, seed, None, limits, {}, None)
    feedback.inference_s = 0.1
    feedback.delivery_s = 0.08
    with pytest.raises(PauseApproach, match="Frame missing"):
        feedback.sample(phase)
    assert feedback.stamp == seed.stamp_ns
    assert feedback.log["capture_timeouts"] == 1
    assert feedback.log["last_capture_error"] == "Frame missing."


@pytest.mark.parametrize("fixed", [False, True])
@pytest.mark.parametrize("phase", ["moving", "verify"])
@pytest.mark.parametrize("distance, angle, flagged", [
    (0.01, 5, False), (0.06, 0, True), (0.0, 35, True), (0.06, 35, True),
])
def test_seed_motion_is_diagnostic_only(phase, distance, angle, flagged, fixed):
    """Keep measured motion and exposure time even when the command holds the seed."""
    seed = TargetPose(1, "base", "mesh", np.eye(4))
    pose = np.eye(4)
    pose[0, 3] = distance
    pose[:3, :3] = Rotation.from_euler("z", angle, degrees=True).as_matrix()
    frame = SimpleNamespace(stamp_ns=2)
    camera = Mock()
    camera.node.get_clock.return_value.now.return_value.nanoseconds = frame.stamp_ns
    camera.capture.return_value = frame
    tracker = Mock(last_status=TrackingStatus("tracking"))
    pool = Mock()
    pool.submit.return_value.done.return_value = True
    pool.submit.return_value.result.return_value = TargetPose(frame.stamp_ns, "base", "mesh", pose)
    grasp = GraspCandidate(np.eye(4), "base", seed.stamp_ns, 0.8, 0.07, "preset", 0.07)
    pick = Pick(grasp, np.eye(4), np.zeros(3), np.ones(3))
    limits = dict(max_frame_age_s=0.35, recovery_timeout_s=4.0, max_translation_m=0.05, max_rotation_deg=30)
    feedback = Feedback(tracker, camera, seed, pick, dict(limits, fixed_target=fixed), {"samples": []}, pool)

    corrected = feedback.sample(phase)

    np.testing.assert_allclose(corrected.candidate.pose, np.eye(4) if fixed else pose)
    np.testing.assert_allclose(corrected.pregrasp, np.eye(4) if fixed else pose)
    assert corrected.candidate.stamp_ns == frame.stamp_ns
    sample, = feedback.log["samples"]
    np.testing.assert_allclose(sample["motion_from_seed"], pose)
    assert sample["translation_m"] == pytest.approx(distance)
    assert sample["rotation_deg"] == pytest.approx(angle)
    assert sample["over_limit"] is flagged


@pytest.mark.parametrize("scale", (0, -0.1, 1.1, float("nan"), True))
def test_staged_scale_must_be_a_valid_moveit_fraction(scale):
    """Reject invalid scaling before starting the monitored motion."""
    config = {"target_tracker": "foundationpose", "staged_closed_loop": {"approach_scale": scale}}
    with pytest.raises(ValueError, match="approach_scale"):
        select_strategy(config, "staged_closed_loop")


@pytest.mark.parametrize("scale", (None, 0.11))
def test_staged_interrupt_uses_the_new_pregrasp_for_replanning(scale):
    """Replanning must use the new destination and preserve any travel scaling."""
    home = np.eye(4)
    moved = home.copy()
    moved[1, 3] = 0.020
    first = SimpleNamespace(pregrasp=home, world_object=lambda frame: None)
    second = SimpleNamespace(pregrasp=moved, world_object=lambda frame: None)
    samples = iter([first, second, second])
    paths = []

    def move(goal, *, monitor):
        """Run one observation on each commanded segment, propagating interruptions."""
        paths.append(goal)
        monitor()

    def segment(name, pose, state, **options):
        """Check every monitored request, including retries after a retarget."""
        assert name == "pregrasp" and options["scale"] == scale
        return pose

    planner = SimpleNamespace(frame="base", finger_contact=lambda allowed: None,
                              apply=lambda objects: None, state=lambda: None,
                              segment=segment)
    ctx = SimpleNamespace(planner=planner, executor=SimpleNamespace(move=move),
                          check_clearance=lambda pick: None, measured_tcp=lambda: None,
                          complete=lambda stream, pick: pick)
    feedback = SimpleNamespace(
        log={}, limits=dict(max_replans=1, interrupt_translation_m=0.012, interrupt_rotation_deg=10),
        stationary=lambda phase: next(samples), sample=lambda phase: second,
        aligned=lambda tcp, goal: len(paths) == 2,
    )
    if scale is not None:
        feedback.limits["approach_scale"] = scale
    assert staged_closed_loop.execute(ctx, feedback) is second
    assert feedback.log == {"retargets": 1, "replans": 1}
    np.testing.assert_allclose(paths, [home, moved])


@pytest.mark.parametrize("interrupted", [False, True])
def test_staged_retry_budget_distinguishes_tracking_from_alignment(interrupted):
    """Exhausting a pause budget must not authorize a grasp change."""
    ctx = Mock()
    feedback = Mock(log={"pauses": 0}, limits={"max_replans": 0})
    feedback.aligned.return_value = False
    if interrupted:
        ctx.executor.move.side_effect = PauseApproach("No valid sample.")
    with pytest.raises(RuntimeError) as caught:
        staged_closed_loop.execute(ctx, feedback)
    if interrupted:
        assert not isinstance(caught.value, NoPlan)
    else:
        assert isinstance(caught.value, NoPlan) and caught.value.reason == "alignment"
    ctx.complete.assert_not_called()


def test_servo_stops_once_and_clears_expired_visual_target():
    """A current arm transform must not keep an old visual goal active."""
    from builtin_interfaces.msg import Time

    sent = []
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000, to_msg=lambda: Time(sec=1)))
    tf = SimpleNamespace(header=SimpleNamespace(stamp=Time(sec=1)))
    loop = ServoLoop.__new__(ServoLoop)
    loop.lock = Lock()
    loop.failure = None
    loop.command = (np.eye(4), 600_000_000, float("inf"), {})
    loop.ctx = SimpleNamespace(planner=SimpleNamespace(frame="base"))
    loop.options = {"max_frame_age_s": 0.35}
    loop.node = SimpleNamespace(get_clock=lambda: clock)
    loop.buffer = SimpleNamespace(lookup_transform=lambda *args: tf)
    loop.publisher = SimpleNamespace(publish=sent.append)
    loop.log = {"watchdog_holds": 0}
    loop._tick()
    loop._tick()
    assert loop.command is None and loop.failure is None and loop.log["watchdog_holds"] == 1
    assert len(sent) == 1 and sent[0].header.frame_id == "base"
    for vector in (sent[0].twist.linear, sent[0].twist.angular):
        assert (vector.x, vector.y, vector.z) == (0.0, 0.0, 0.0)


def test_guided_travel_follows_detour_before_tracking_endpoint():
    """Prevent shortcuts and require a new path after a large shift."""
    path = np.tile(np.eye(4), (4, 1, 1))
    path[1:, :3, 3] = [[.1, 0, 0], [.1, .1, 0], [0, .1, 0]]
    guide = visual_servoing.TravelGuide(path, dict(lookahead_m=.04, lookahead_rad=.25))
    moved = path[-1].copy()
    moved[2, 3] = .009
    waypoint, final = guide.target(path[0], moved)
    np.testing.assert_allclose(waypoint[:3, 3], [.1, 0, .003])
    assert not final
    with pytest.raises(PauseApproach):
        guide.target(path[0], path[0])
    assert not guide.target(path[1], moved)[1]
    waypoint, final = guide.target(path[2], moved)
    assert final and np.array_equal(waypoint, moved)


def test_planned_hybrid_uses_action_only_before_pregrasp(monkeypatch):
    """Keep the tool under Servo control until alignment with the tracked grasp."""
    config = load_interactive(SESSION, route="preset", scene="stock", strategy="hybrid_servoing")["pipeline"]
    limits = dict(config["hybrid_servoing"], max_replans=0)
    ctx = Mock(config=config)
    pick = Mock(candidate=SimpleNamespace(pose=np.eye(4), stamp_ns=1), pregrasp=np.eye(4))
    feedback = Mock(limits=limits, log={})
    feedback.stationary.return_value = feedback.sample.return_value = pick
    ctx.measured_tcp.return_value = np.eye(4)
    ctx.finish.return_value = None, "carry"
    ctx.complete.side_effect = lambda fb, current: Approach.complete(ctx, fb, current)
    loop = Mock()
    loop.active.return_value = nullcontext()
    monkeypatch.setattr(visual_servoing, "ServoLoop", lambda *args: loop)
    assert visual_servoing.execute(ctx, feedback) == (pick, "carry")
    ctx.executor.move.assert_called_once()
    assert ctx.planner.segment.call_args.args[0] == "pregrasp"
    assert not feedback.log["planned_insertion"]
    assert loop.target.call_args.args[2] == "insertion"


def test_stall_requires_continuous_low_scale_far_from_goal():
    """Reset on expired scale, aligned TCP, translation, rotation or a phase change."""
    monitor = visual_servoing.StallMonitor(dict(
        stall_scale=.05, stall_translation_m=.001, stall_rotation_deg=.5,
        position_tolerance_m=.003, rotation_tolerance_deg=4, stall_window_s=1.,
    ))
    goal = np.eye(4)
    goal[0, 3] = .1
    pose = np.eye(4)
    for tick in range(10):
        assert monitor.update(tick * 10**8, .002, pose, goal, "travel") is None
    event = monitor.update(10**9, .002, pose, goal, "travel")
    assert event["seconds"] == 1 and event["remaining_m"] == .1
    for scale in (None, 1., 0., .05):
        assert monitor.update(10**9, scale, pose, goal, "travel") is None
        assert monitor.anchor is None
    for tick in range(20):
        pose[:3, :3] = Rotation.from_euler("x", tick, degrees=True).as_matrix()
        assert monitor.update(tick * 10**8, .002, pose, goal, "travel") is None
    for tick in range(20, 40):
        pose[1, 3] += .002
        assert monitor.update(tick * 10**8, .002, pose, goal, "travel") is None
    assert monitor.update(5 * 10**9, .001, pose, goal, "travel") is None
    assert monitor.update(5 * 10**9, .001, pose, goal, "insertion") is None
    assert monitor.update(5 * 10**9, .001, pose, pose, "insertion") is None
    assert monitor.anchor is None


@pytest.mark.parametrize("field,value", [
    ("travel_mode", "planned"), ("lookahead_m", 0.), ("lookahead_rad", float("inf")),
    ("stall_window_s", -1), ("stall_scale", 1.01), ("stall_rotation_deg", False),
])
def test_guidance_parameters_are_validated(field, value):
    """Fail invalid travel or stall limits before any arm motion."""
    config = dict(target_tracker="foundationpose", planning_frame="dummy_link",
                  full_servoing={"travel_mode": "guided", field: value})
    with pytest.raises(ValueError, match=field):
        select_strategy(config, "full_servoing")


def test_stall_holds_until_stopped_and_prioritizes_fatal_status(monkeypatch):
    """Publish a zero command and do not turn a subsequent halt into a recoverable pick."""
    from builtin_interfaces.msg import Time

    loop = ServoLoop.__new__(ServoLoop)
    loop.lock = Lock()
    loop.failure = loop.stall = None
    loop.started = True
    loop.scale_stamp, loop.scale = 10**9, .002
    stamp = Time(sec=1)
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**9, to_msg=lambda: stamp))
    loop.node = SimpleNamespace(get_clock=lambda: clock)
    loop.log = dict(servo_status={})
    loop.ctx = SimpleNamespace(planner=SimpleNamespace(frame="dummy_link", flange_from_tcp=np.eye(4)))
    loop.monitor = Mock()
    loop.monitor.update.return_value = dict(phase="travel", seconds=1.)
    loop.options = {"max_frame_age_s": .35}
    loop.command = np.eye(4), 10**9, float("inf"), dict(phase="travel")
    loop.buffer = Mock()
    loop.buffer.lookup_transform.return_value.header.stamp = stamp
    loop.publisher = Mock()
    monkeypatch.setattr(visual_servoing, "transform_matrix", lambda _: np.eye(4))
    loop._tick()
    assert loop.command is None and loop.log["servo_stalls"] == [loop.stall]
    stop = loop.publisher.publish.call_args.args[0].twist
    assert all(getattr(v, axis) == 0. for v in (stop.linear, stop.angular) for axis in "xyz")
    with pytest.raises(NoPlan) as caught:
        loop.target(Mock(), np.eye(4), "travel")
    assert caught.value.reason == "servo_stall"
    loop._status(SimpleNamespace(data=4))
    with pytest.raises(RuntimeError, match="halted"):
        loop.target(Mock(), np.eye(4), "travel")
