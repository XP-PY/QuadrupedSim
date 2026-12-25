"""Constrain the final direction of one MoveIt path to the grasp TCP."""

from moveit_msgs.srv import GetPlanningScene
import numpy as np
from rclpy.serialization import serialize_message

from .path import joint_path, path_model
from .planner import NoPlan
from .ros_calls import service


def reusable_grasp(ctx, feedback, model, start, goal):
    """Recheck a selected trajectory from the stopped arm against the updated scene.

    Returns:
        The original timed reference if it still matches the live start and TCP
        and clears the scene with open fingers. Otherwise None requests replanning.
    """
    from .control_strategies.mpc import collision_samples

    entry = dict(index=ctx.report["candidate"]["index"], reused=False)
    feedback.log.setdefault("preflight_checks", []).append(entry)
    if ctx.preflight_start is None or not ctx.initial_plan[0].points:
        entry["reason"] = "missing_path"
        return None
    plan = ctx.initial_plan[0]
    names = model.names()
    initial = ctx.preflight_start.joint_state
    live = start.joint_state
    measured = np.array([live.position[live.name.index(name)] for name in names])
    prior = np.array([initial.position[initial.name.index(name)] for name in names])
    entry["start_error_rad"] = float(np.max(np.abs(measured - prior)))
    # Match the continuity tolerance of a zero-time knot in Reference.
    if not np.isfinite(entry["start_error_rad"]) or entry["start_error_rad"] > .001:
        entry["reason"] = "start_changed"
        return None
    joints = joint_path(start, plan, names)
    endpoint = model.forward(joints[-1:])[0] @ ctx.planner.flange_from_tcp
    if not feedback.aligned(endpoint, goal):
        entry["reason"] = "target_changed"
        return None
    ctx.executor.require_open(start)
    opening = live.position[live.name.index("left_finger_joint")]
    scene = service(ctx.planner.node, ctx.planner.get_service, GetPlanningScene.Request()).scene
    model.snapshot(serialize_message(scene))
    samples = collision_samples(measured, joints[1:])
    entry["samples"] = len(samples)
    if not model.valid_horizon(samples, opening, np.eye(4)):
        entry["reason"] = "path_invalid"
        return None
    entry.update(reused=True, reason="validated")
    return plan


def terminal_samples(points, tcp, goal, length):
    """Keep the OMPL prefix outside the terminal region and drop its unconstrained end."""
    distance = np.linalg.norm(tcp[:, :3, 3] - goal[:3, 3], axis=1)
    near = np.flatnonzero(distance <= 2 * length)
    return points[:max(1, int(near[0]) if len(near) else len(points) - 1)]


def check_direction(poses, goal, length):
    """Reject lateral entry or backward motion in the final half of the guide."""
    relative = (poses[:, :3, 3] - goal[:3, 3]) @ goal[:3, :3]
    near = np.flatnonzero(np.linalg.norm(relative, axis=1) <= length * .5)
    if not len(near):
        raise NoPlan("The terminal path missed the grasp.", "direction")
    end = relative[near[0]:]
    if (np.linalg.norm(end[:, :2], axis=1).max() > .002 or np.max(end[:, 2]) > .001
            or np.any(np.diff(end[:, 2]) < -.0005)):
        raise NoPlan("The terminal path crosses the grasp laterally.", "direction")


def shape_goal_path(planner, start, trajectory, goal, options, row):
    """Replace the final tangent of a path already planned to the grasp itself.

    Trace backwards from the solved grasp branch. Join this local Cartesian
    guide to the OMPL prefix and retime the whole path once with MoveIt TOTG.
    No separate standoff IK goal, control handoff or stop is required.
    """
    from .control_strategies.direct import timed_path
    from .control_strategies.mpc import ReplanRequired
    from .control_strategies.mpc_control import motion_limits

    model = path_model(planner)
    names = model.names()
    if not hasattr(planner, "_goal_caps"):
        planner._goal_caps = motion_limits(planner, names, options, scale=options["approach_scale"])
    state = planner.endpoint(start, trajectory)
    points = joint_path(start, trajectory, names)
    tcp = np.asarray(model.forward(points)) @ planner.flange_from_tcp
    gap = start.joint_state.position[start.joint_state.name.index("left_finger_joint")]
    scene = service(planner.node, planner.get_service, GetPlanningScene.Request()).scene
    model.snapshot(serialize_message(scene))
    distance = np.linalg.norm(tcp[0, :3, 3] - goal[:3, 3])
    length = min(options["terminal_distance_m"], distance)
    if length < .005:
        # For a near-stationary orientation correction do not back away first.
        check_direction(tcp, goal, .005)
        return trajectory
    for span in (length, length * .5):
        guide = tcp[-1].copy()
        guide[:3, 3] -= span * guide[:3, 2]
        try:
            reverse = planner.straight_to(guide, state, scale=options["approach_scale"])
            tail = joint_path(state, reverse, names)[::-1]
            if len(tail) < 2 or np.max(np.abs(np.ptp(tail, axis=0))) > np.pi:
                raise NoPlan("Invalid terminal guide.", "direction")
            prefix = terminal_samples(points, tcp, goal, span)
            path = np.vstack((prefix, tail))
            plan, joints, _ = timed_path(model, path, planner._goal_caps, gap, np.eye(4))
            check_direction(np.asarray(model.forward(joints)) @ planner.flange_from_tcp, goal, span)
        except (NoPlan, ReplanRequired) as exc:
            row.setdefault("direction_failures", []).append(str(exc))
            continue
        row["terminal_m"] = float(span)
        return plan
    raise NoPlan("No collision-free terminal direction for this grasp.", "direction")
