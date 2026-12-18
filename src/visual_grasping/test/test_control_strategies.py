"""Regression tests for motion correction, controller selection, and preset fallback."""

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
from visual_grasping.planning_execution.control_strategies import CONTROLLERS, staged_closed_loop
from visual_grasping.planning_execution.control_strategies.feedback import Feedback, PauseApproach, Pick
from visual_grasping.planning_execution.control_strategies.visual_servoing import ServoLoop, velocity
from visual_grasping.planning_execution.planner import NoPlan
from visual_grasping.planning_execution.preset_refinement import adjusted, pick_options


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
    for name in ("visual_servoing", "staged_closed_loop"):
        with pytest.raises(ValueError, match="requires a target tracker"):
            select_strategy({"target_tracker": "none"}, name)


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


def test_originals_precede_search_and_budget_is_finite(monkeypatch):
    """Preserve source indices and limit the number of fallback trials per observation."""
    import visual_grasping.planning_execution.preset_refinement as refinement

    def fake_check(*args):
        """Return the CAD checker interface with unobstructed contacts."""
        return SimpleNamespace(feasible=lambda grasp: True)

    monkeypatch.setattr(refinement, "ContactCheck", fake_check)
    pose = np.eye(4)
    pose[2, 3] = 0.1
    candidates = [GraspCandidate(pose, "base", 1, score, 0.07, "preset", 0.07)
                  for score in (0.2, 0.9)]
    tool = dict(min_gap_m=0.01, max_gap_m=0.074, finger_width_m=0.01, finger_span_m=0.02,
                finger_depth_m=0.06, finger_sweep_center_m=np.zeros(3), mount_tcp_m=np.zeros(3))
    params = dict(enabled=True, max_attempts=1, insertion_m=0.005, lateral_m=0.003,
                  yaw_deg=5, approach_delta_m=0.01, narrow_by_m=0.004)
    config = dict(support_z_m=0, preset_refinement=params, preset_mesh={}, preset_seed=object())
    obs = SimpleNamespace(planning_frame="base", stamp_ns=1)
    report = {}
    choices = pick_options(candidates, np.zeros(3), obs, tool, config, None, [], report)
    assert [(i, change) for i, _, _, _, change in choices] == [
        (1, None), (2, None), (1, {"insertion_m": 0.005})
    ]
    assert report["refinement"]["attempts"] == 1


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


@pytest.mark.parametrize("phase", ["moving", "verify"])
@pytest.mark.parametrize("distance, angle, flagged", [
    (0.01, 5, False), (0.06, 0, True), (0.0, 35, True), (0.06, 35, True),
])
def test_seed_motion_is_diagnostic_only(phase, distance, angle, flagged):
    """Keep the full corrected grasp and log large changes without interrupting control."""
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
    feedback = Feedback(tracker, camera, seed, pick, limits, {"samples": []}, pool)

    corrected = feedback.sample(phase)

    np.testing.assert_allclose(corrected.candidate.pose, pose)
    np.testing.assert_allclose(corrected.pregrasp, pose)
    sample, = feedback.log["samples"]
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
