"""Regression tests for a single gripper stroke and paired pressure confirmation."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from rclpy.time import Time
from sensor_msgs.msg import JointState

from visual_grasping.configuration import force_closure, select_strategy
from visual_grasping.planning_execution.contact import PadContact
from visual_grasping.planning_execution.executor import RosActions


def measurement(ms, left, right):
    """Return a force sensor sample in newtons at a simulated timestamp."""
    state = JointState(name=["left_pad", "right_pad"], effort=[float(left), float(right)])
    state.header.stamp = Time(nanoseconds=ms * 10**6).to_msg()
    return state


def sensor():
    """Start with unloaded fingers and an available sensor before motion."""
    contact = PadContact(dict(contact_force_n=2., contact_hold_s=.06), {})
    contact.receive(measurement(5, 0, 0))
    return contact


def test_one_stroke_and_hold():
    """Require just one command even when an object prevents full closure."""
    executor = RosActions.__new__(RosActions)
    executor.contact = sensor()
    executor.node = Mock()
    executor.node.get_clock.return_value.now.side_effect = [
        SimpleNamespace(nanoseconds=10_000_000), SimpleNamespace(nanoseconds=160_000_000),
        SimpleNamespace(nanoseconds=160_000_000)]
    executor.minimum, executor.maximum = 0., .120

    def grasp(gap, *, monitor=None):
        """Simulate a load that persists after the pads have landed."""
        for ms in range(30, 160, 10):
            executor.contact.receive(measurement(ms, 18, 21))
        return .045

    executor.grip = Mock(side_effect=grasp)
    assert executor.close() == .045
    executor.grip.assert_called_once_with(0., monitor=None)
    assert executor.contact.log["first_stable_ns"] == 90_000_000
    assert executor.contact.log["stable"]


@pytest.mark.parametrize("failure", ["empty", "one_sided", "transient", "lost", "stale", "invalid"])
def test_unconfirmed_grip(failure):
    """Neither a mechanical stop nor a force spike alone authorizes lift."""
    contact = sensor()
    contact.begin(10_000_000)
    for ms in range(20, 150, 10):
        if failure == "lost" and 60 <= ms < 120:
            continue
        left = 0 if failure == "transient" and ms > 80 else 21
        contact.receive(measurement(ms, left, 0 if failure == "one_sided" else 22))
    if failure == "invalid":
        contact.receive(measurement(150, float("nan"), 12))
    with pytest.raises(RuntimeError):
        contact.verify(300_000_000 if failure == "stale" else 160_000_000,
                       0. if failure == "empty" else .04, 0.)


def test_force_closure_is_opt_in():
    """Preserve old configs while refusing missing feedback and invalid modes."""
    config = dict(target_tracker="foundationpose", ik_interp_mpc={"closure": "single"})
    select_strategy(config, "ik_interp_mpc")
    assert force_closure(config)
    select_strategy(config, "mpc")
    assert not force_closure(config)
    with pytest.raises(RuntimeError, match="feedback"):
        sensor().begin(100_000_000)
    config["ik_interp_mpc"]["closure"] = "immediate"
    with pytest.raises(ValueError, match="closure"):
        select_strategy(config, "ik_interp_mpc")


@pytest.mark.parametrize("mode", ["hold", "blocked", "expired", "departed", "lost", "touch_during_frame"])
def test_mpc_grip_gate(mode):
    """Keep the arm loop live through closure, without closing on an invalid sweep."""
    from time import monotonic

    import numpy as np

    from visual_grasping.planning_execution.control_strategies.mpc import ReplanRequired
    from visual_grasping.planning_execution.control_strategies.mpc_control import RollingControl
    from visual_grasping.planning_execution.control_strategies.feedback import PauseApproach

    loop = RollingControl.__new__(RollingControl)
    loop.node = Mock()
    loop.node.get_clock.return_value.now.return_value.nanoseconds = 1_000_000_000
    loop.ctx, loop.model = Mock(), Mock()
    loop.ctx.tool = dict(min_gap_m=0., max_gap_m=.12)
    loop.ctx.report = {}
    loop.names = [f"joint{i}" for i in range(1, 7)]
    state = JointState(name=loop.names + ["left_finger_joint"], position=[0.] * 7, velocity=[0.] * 7)
    state.header.stamp = Time(seconds=1).to_msg()
    loop.ctx.planner.joints = state
    loop.ctx.measured_tcp.return_value = np.eye(4)
    loop.model.valid_closure.return_value = mode != "blocked"
    loop.delta = np.eye(4)
    loop.log, loop.options = {}, dict(max_frame_age_s=.35)
    loop.stamp = 900_000_000
    loop.expires = monotonic() + (-1. if mode == "expired" else 1.)
    loop.error = None
    loop.update = Mock()
    contact = loop.ctx.executor.contact
    contact.stable.return_value = False
    feedback = Mock()
    feedback.aligned.side_effect = [True, mode not in ("departed", "touch_during_frame")]
    if mode == "touch_during_frame":
        loop.holding = False
        loop.options["hold_on_contact"] = True
        contact.log = {}
        contact.touched.side_effect = [False, True]
    observed = SimpleNamespace(candidate=SimpleNamespace(pose=np.eye(4)))
    feedback.sample.return_value = observed
    if mode == "lost":
        feedback.sample.side_effect = PauseApproach("Lost image")

    def close(monitor):
        """Trigger one update and a second exposure that coincides with firm contact."""
        monitor()
        if mode == "touch_during_frame":
            return
        contact.stable.side_effect = [False, True]
        monitor()

    loop.ctx.close_gripper.side_effect = close
    if mode == "touch_during_frame":
        assert loop.close_on_target(feedback, observed) is observed
        assert loop.holding and loop.closed
        feedback.sample.assert_called_once_with("moving")
        assert feedback.aligned.call_count == 1
        loop.update.assert_not_called()
        assert contact.log["arm_hold_ns"] == 1_000_000_000
    elif mode == "hold":
        assert loop.close_on_target(feedback, observed) is observed
        assert loop.holding and loop.closed
        loop.update.assert_called_once_with(observed)
        feedback.tracker.finish.assert_called_once()
    elif mode in ("blocked", "expired"):
        with pytest.raises(ReplanRequired if mode == "blocked" else PauseApproach):
            loop.close_on_target(feedback, observed)
        loop.ctx.close_gripper.assert_not_called()
    else:
        with pytest.raises(RuntimeError, match="tolerance|interrupted"):
            loop.close_on_target(feedback, observed)
        assert loop.holding and not loop.closed
        loop.ctx.close_gripper.assert_called_once()


def test_first_touch_stops_alignment_without_authorizing_lift():
    """One-sided contact holds the arm but cannot pass the two-pad confirmation."""
    from visual_grasping.planning_execution.control_strategies.mpc_control import RollingControl

    contact = sensor()
    contact.begin(10_000_000)
    loop = RollingControl.__new__(RollingControl)
    loop.ctx = SimpleNamespace(executor=SimpleNamespace(contact=contact))
    loop.node = Mock()
    loop.node.get_clock.return_value.now.return_value.nanoseconds = 25_000_000
    loop.options = dict(hold_on_contact=True)
    assert not loop.hold_position()
    contact.receive(measurement(20, 3, 0))
    assert loop.hold_position()
    assert contact.log["arm_hold_ns"] == 25_000_000
    contact.receive(measurement(25, 0, 0))
    assert loop.hold_position()
    with pytest.raises(RuntimeError, match="bilateral"):
        contact.verify(26_000_000, .04, 0.)
    contact.begin(27_000_000)
    assert "arm_hold_ns" not in contact.log
    assert not contact.touched(27_000_000)


def test_overload_remains_latched_after_impact():
    """A dangerous peak invalidates even a later steady grip."""
    contact = sensor()
    contact.begin(10_000_000)
    contact.receive(measurement(20, 46, 4))
    for ms in range(30, 120, 10):
        contact.receive(measurement(ms, 4, 5))
    assert contact.stable(110_000_000)
    with pytest.raises(RuntimeError, match="per-pad"):
        contact.touched(110_000_000)
    with pytest.raises(RuntimeError, match="per-pad"):
        contact.verify(110_000_000, .03, 0.)


@pytest.mark.parametrize("key,value", [
    ("retrace_lift", "false"), ("hold_on_contact", 1), ("contact_limit_n", 1.9),
])
def test_invalid_pickup_configuration(key, value):
    """Reject ambiguous flags and overload limits below contact detection."""
    config = dict(target_tracker="foundationpose", ik_interp_mpc={key: value})
    with pytest.raises(ValueError, match=key):
        select_strategy(config, "ik_interp_mpc")
