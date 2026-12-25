"""Execute checked joint trajectories directly with visual updates at measured stops."""

from types import SimpleNamespace
import time

from moveit_msgs.srv import GetPlanningScene
import numpy as np
from rclpy.duration import Duration
from rclpy.serialization import serialize_message
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ..path import path_model
from ..planner import NoPlan
from ..ros_calls import service
from .feedback import PauseApproach, pose_error
from .ik_interp_mpc import IKInterpolation
from .mpc import Reference, ReplanRequired, collision_samples
from .mpc_control import checked_tcp, goal_for, motion_limits, ordered, target_delta


class Redirect(RuntimeError):
    """Request cancellation of the running action before replacing the remaining path."""


def sample_path(reference):
    """Sample a time-indexed reference at both endpoints and at most 40 ms apart."""
    times = np.linspace(0., reference.duration, max(2, int(np.ceil(reference.duration / .04)) + 1))
    return np.asarray(reference.path(times[None, :])).T.copy()


def remaining_path(path, measured):
    """Discard completed waypoints and anchor the remaining path at a measured stop."""
    nearest = int(np.argmin(np.linalg.norm(path - measured, axis=1)))
    return np.vstack((measured, path[min(nearest + 1, len(path) - 1):]))


def timed_path(model, points, caps, opening, delta):
    """Retime and check joint commands, using an attached payload when delta is None."""
    try:
        timed = model.retime(points, *caps)
    except (ValueError, RuntimeError) as error:
        raise ReplanRequired(f"Cannot time corrected trajectory: {error}") from error
    stamps, joints = timed[:, 0], timed[:, 1:]
    if (len(stamps) < 2 or not np.isfinite(timed).all() or stamps[0] != 0.
            or np.any(np.diff(stamps) <= 0.) or np.max(abs(joints[[0, -1]] - points[[0, -1]])) > .0001):
        raise ReplanRequired("Invalid timing or endpoint on corrected trajectory.")
    if np.any(np.ptp(joints, axis=0) > np.pi):
        raise ReplanRequired("Corrected trajectory exceeds the joint sweep limit.")
    # Use position-only knots so the controller interpolates the checked line segments.
    samples = collision_samples(joints[0], joints[1:])
    valid = (model.valid_payload(samples, opening) if delta is None
             else model.valid_horizon(samples, opening, delta))
    if not valid:
        raise ReplanRequired("MoveIt rejected the retimed trajectory.")
    trajectory = JointTrajectory(joint_names=model.names())
    for stamp, row in zip(stamps[1:], joints[1:]):
        trajectory.points.append(JointTrajectoryPoint(
            positions=row.tolist(), time_from_start=Duration(seconds=float(stamp)).to_msg()))
    return trajectory, joints, float(stamps[-1])


def stopped_state(planner, names):
    """Wait for residual joint motion to settle after cancelling a trajectory."""
    deadline = time.monotonic() + 1.5
    while time.monotonic() < deadline:
        state = planner.state()
        _, speed = ordered(state.joint_state, names)
        if np.max(abs(speed)) <= .03:
            return state
    raise PauseApproach("Arm did not settle before the next direct trajectory.")


def follow(ctx, feedback, phase, caps, tcp, corrector, deadline):
    """Track one MoveIt segment and issue full, collision-checked replacement actions.

    A visual redirect cancels the previous action and waits for its terminal
    state. Reuse its unexecuted suffix rather than returning to the old start.
    The GPU model treats the entire tool as one collision body. Insertion uses
    MoveIt's finger-only contact policy and local IK for both controllers.
    """
    planner = ctx.planner
    model = path_model(planner)
    names = model.names()
    options = feedback.limits
    log = feedback.log
    anchor = feedback.stationary("preplan")
    ctx.check_clearance(anchor)
    planner.finger_contact(phase == "descent")
    planner.apply(objects=[anchor.world_object(planner.frame)])
    start = stopped_state(planner, names)
    if feedback.aligned(ctx.measured_tcp(), goal_for(anchor, phase)):
        return anchor
    plan = planner.segment(phase, goal_for(anchor, phase), start, scale=options["approach_scale"])
    snapshot = service(planner.node, planner.get_service, GetPlanningScene.Request()).scene
    model.snapshot(serialize_message(snapshot))
    q, _ = ordered(start.joint_state, names)
    reference = Reference(plan, names, q)
    gpu = corrector is not None and phase == "pregrasp"
    while time.monotonic() < deadline:
        measured = stopped_state(planner, names)
        current = feedback.stationary("preplan")
        began = time.monotonic()
        state = measured.joint_state
        ctx.check_clearance(current)
        goal = goal_for(current, phase)
        if feedback.aligned(ctx.measured_tcp(), goal):
            return current
        q, v = ordered(state, names)
        ctx.executor.require_open(measured)
        joint = state.position[state.name.index("left_finger_joint")]
        delta = target_delta(anchor, current)
        if gpu:
            request = SimpleNamespace(ctx=ctx, goal=goal, reference=reference, progress=0.,
                                      delta=delta, stamp=current.candidate.stamp_ns)
            corrected = corrector.correct(request, current, q, v, joint)
            points = sample_path(corrected)
        else:
            ik = IKInterpolation(options, model.position_limits(), reference, tcp)
            ik.retarget(goal)
            points = ik.path(np.linspace(0., reference.duration,
                                         max(2, int(np.ceil(reference.duration / .04)) + 1)))
        points[0] = q
        trajectory, joints, duration = timed_path(model, points, caps, joint, delta)
        stamp = current.candidate.stamp_ns
        elapsed = time.monotonic() - began
        age = max(log["samples"][-1]["age_s"] + elapsed,
                  (planner.node.get_clock().now().nanoseconds - stamp) * 1e-9)
        if age > options["max_frame_age_s"]:
            raise PauseApproach("Direct trajectory observation expired before dispatch.")
        if time.monotonic() >= deadline:
            break
        event = dict(phase=phase, method="curobo" if gpu else "ik_interp", stamp_ns=stamp,
                     duration_s=duration, points=len(joints), planning_ms=round(elapsed * 1000, 2),
                     goal_tcp=goal.tolist(), status="running")
        log["direct_paths"].append(event)

        def monitor():
            """Reject stale, obstructed or displaced goals while the action is active."""
            observed = feedback.sample("moving")
            if time.monotonic() >= deadline:
                raise RuntimeError(f"Direct trajectory timed out during {phase}.")
            ctx.check_clearance(observed)
            distance, angle = pose_error(goal, goal_for(observed, phase))
            if distance > options["update_translation_m"] or angle > options["update_rotation_deg"]:
                event.update(shift_m=distance, turn_deg=angle)
                raise Redirect("Visual target changed during trajectory execution.")

        try:
            ctx.executor.move(trajectory, monitor=monitor)
        except Redirect:
            log["retargets"] += 1
            event["status"] = "redirect"
            stopped = stopped_state(planner, names)
            q, _ = ordered(stopped.joint_state, names)
            reference = Reference.from_samples(remaining_path(joints, q), .02)
            continue
        except Exception:
            event["status"] = "interrupted"
            raise
        event["status"] = "completed"
        return feedback.stationary("verify")
    raise RuntimeError(f"Direct trajectory timed out during {phase}.")


def execute(ctx, feedback, *, corrector=None):
    """Run monitored pregrasp and insertion actions without a predictive controller."""
    log, options = feedback.log, feedback.limits
    planner = ctx.planner
    model = path_model(planner)
    names = model.names()
    caps = motion_limits(planner, names, options)
    tcp = checked_tcp(planner, model)
    log.setdefault("direct_paths", [])
    log.setdefault("retargets", 0)
    deadline = time.monotonic() + options["timeout_s"]
    phase = "pregrasp"
    for retry in range(options["max_replans"] + 1):
        try:
            while time.monotonic() < deadline:
                current = follow(ctx, feedback, phase, caps, tcp, corrector, deadline)
                ctx.check_clearance(current)
                if not feedback.aligned(ctx.measured_tcp(), goal_for(current, phase)):
                    raise ReplanRequired("Direct endpoint changed after stopping.")
                if phase == "pregrasp":
                    phase = "descent"
                    continue
                result = ctx.complete(feedback, current)
                if result is not None:
                    return result
                raise ReplanRequired("Direct grasp changed during carry validation.")
            raise RuntimeError(f"Direct trajectory timed out during {phase}.")
        except (PauseApproach, ReplanRequired) as error:
            log["pauses"] += 1
            log.setdefault("direct_interruptions", []).append(dict(phase=phase, reason=str(error)))
            if retry == options["max_replans"]:
                if isinstance(error, PauseApproach):
                    raise RuntimeError(f"Direct tracking unavailable: {error}") from error
                raise NoPlan(str(error), "direct_replan") from error
            log["replans"] += 1
