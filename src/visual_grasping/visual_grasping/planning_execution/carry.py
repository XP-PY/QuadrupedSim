"""Collision-checked transport from a closed grasp to the placement surface."""

from dataclasses import dataclass, replace

from moveit_msgs.srv import GetPlanningScene
import numpy as np
from rclpy.serialization import serialize_message
from scipy.spatial.transform import Rotation

from .candidate_checks import offset
from .control_strategies.direct import timed_path
from .control_strategies.mpc import ReplanRequired
from .control_strategies.mpc_control import motion_limits
from .path import joint_path, path_model
from .planner import NoPlan
from .ros_calls import service


@dataclass(frozen=True)
class CarryRoute:
    """Store one complete transport option in the arm base frame.

    Attributes:
        lift: Ordered pairs of segment name and 4 x 4 TCP pose in meters.
        above: Transfer endpoint above the release position (4 x 4).
        placed: Release pose at the requested support clearance (4 x 4).
        defer_transfer: Check transport only after measuring a completed pickup.
    """

    lift: tuple[tuple[str, np.ndarray], ...]
    above: np.ndarray
    placed: np.ndarray
    defer_transfer: bool = False

    def record(self):
        """Describe the chosen lift in a task report without serializing a trajectory."""
        return {
            "mode": "vertical" if len(self.lift) == 1 else "toward_base",
            "waypoints_m": [pose[:3, 3].tolist() for _, pose in self.lift],
        }


def carry_poses(pose, target_center_m, placement, config):
    """Try a straight lift first, then pull inward above the support if configured.

    The origin of the planning frame is the arm base. Retraction is radial
    in its XY plane, with no change to the payload's orientation, final lift
    height, transport destination or release pose.
    """
    lift = (0., 0., config["lift_m"])
    placed = offset(pose, np.r_[placement - target_center_m[:2], config["placement_clearance_m"]])
    above = offset(placed, lift)
    vertical = offset(pose, lift)
    options = config.get("ik_interp_mpc", {})
    defer = (config.get("control_strategy") == "ik_interp_mpc"
             and options.get("closure") == "follow" and options.get("retrace_lift", False))
    routes = [CarryRoute((("lift", vertical),), above, placed, defer)]
    radial = pose[:2, 3]
    radius = np.linalg.norm(radial)
    distance = config.get("lift_retraction_m", 0.)
    if 0. < distance < radius:
        clear = offset(pose, (0., 0., config["lift_clearance_m"]))
        inward = offset(vertical, np.r_[-distance * radial / radius, 0.])
        routes.append(CarryRoute((("lift_clear", clear), ("lift", inward)), above, placed, defer))
    return routes


def select_carry(planner, start, routes):
    """Select the first feasible lift, including delivery only for coupled routes.

    Restart each alternative at the original grasp state. A failed preflight
    never moves the arm. Service errors propagate without trying another path.

    Raises:
        NoPlan: No route passed the required preflight segments.
    """
    for index, route in enumerate(routes):
        state = start
        try:
            delivery = () if route.defer_transfer else (("transfer", route.above), ("place", route.placed))
            for name, pose in (*route.lift, *delivery):
                trajectory = planner.segment(name, pose, state, preflight=True)
                state = planner.endpoint(state, trajectory)
        except NoPlan:
            if index + 1 == len(routes):
                raise
            continue
        return route
    raise ValueError("No transport routes supplied.")


def execute_lift(planner, executor, route, minimum_m, report):
    """Replan each selected lift segment from measured joints and verify the grip.

    The object must already be attached at the measured flange pose. Stop on a
    failed segment or empty gap before starting another segment.
    """
    state = planner.state()
    for name, pose in route.lift:
        executor.move(planner.segment(name, pose, state))
        state = planner.state()
        checked_gap(executor, state, minimum_m, report, name)
    return state


def reversed_insertion(tracking, current, model, flange_from_tcp):
    """Anchor the last uninterrupted insertion at the measured closed-hand state.

    Discard samples below the current TCP to avoid driving the payload back
    into its support after recoil. Never replay a pregrasp or a prior attempt.
    """
    first = tracking.get("insertion_start_step")
    if first is None or tracking.get("mpc_joints") != list(model.names()):
        raise NoPlan("No matching measured insertion is available.")
    steps = tracking["mpc_steps"][first:]
    history = []
    for step in steps:
        if step["phase"] not in ("descent", "grasp"):
            break
        history.append(step["measured_rad"])
    if not history:
        raise NoPlan("No measured descent samples were recorded.")
    points = np.vstack((current, history[::-1]))
    poses = np.asarray(model.forward(points)) @ flange_from_tcp
    # Keep a contiguous suffix of the reverse path above the support.
    start = np.flatnonzero(poses[:, 2, 3] <= poses[0, 2, 3])[-1] + 1
    if start == len(points):
        raise NoPlan("The reversed insertion does not rise above the grasp.")
    return np.vstack((current, points[start:]))


def plan_retreat(planner, start, tracking, options, vertical):
    """Retime the reverse stroke and check both it and the remaining vertical lift."""
    model = path_model(planner)
    names = model.names()
    positions = dict(zip(start.joint_state.name, start.joint_state.position))
    current = np.array([positions[name] for name in names])
    points = reversed_insertion(tracking, current, model, planner.flange_from_tcp)
    caps = motion_limits(planner, names, options)
    scene = service(planner.node, planner.get_service, GetPlanningScene.Request()).scene
    model.snapshot(serialize_message(scene))
    try:
        trajectory, joints, duration = timed_path(
            model, points, caps, positions["left_finger_joint"], delta=None)
    except ReplanRequired as exc:
        raise NoPlan(str(exc), "retreat") from exc
    tcp = np.asarray(model.forward(joints)) @ planner.flange_from_tcp
    if np.min(tcp[:, 2, 3]) < tcp[0, 2, 3] - .0001:
        raise NoPlan("Retiming lowered the TCP below the closure height.")
    end = tcp[-1]
    lift = end.copy()
    lift[2, 3] = vertical[2, 3]
    if lift[2, 3] > end[2, 3] + .001:
        planner.segment("lift", lift, planner.endpoint(start, trajectory), preflight=True)
    else:
        lift = None
    record = dict(mode="reverse_insertion", measured_points=len(points) - 1,
                  duration_s=duration, waypoints_m=[end[:3, 3].tolist()])
    if lift is not None:
        record["waypoints_m"].append(lift[:3, 3].tolist())
    return trajectory, lift, record


def checked_gap(executor, state, minimum_m, report, name):
    """Stop the arm sequence on an empty or invalid measured jaw opening."""
    gap = executor.measure(state)
    report[f"gap_after_{name}_m"] = gap
    if not np.isfinite(gap) or gap <= minimum_m + .003:
        raise RuntimeError(f"The measured finger gap indicates the object slipped during {name}.")


def pickup(planner, executor, routes, minimum_m, options, report):
    """Prefer a verified reverse stroke, falling back only before the arm moves."""
    start = planner.state()
    checked_gap(executor, start, minimum_m, report, "grip")
    try:
        trajectory, lift, record = plan_retreat(
            planner, start, report["tracking"], options, routes[0].lift[-1][1])
    except NoPlan as exc:
        report["retreat_rejection"] = str(exc)
        route = select_carry(planner, start, routes)
        report["selected_lift"] = route.record()
        return execute_lift(planner, executor, route, minimum_m, report)
    report["selected_lift"] = record
    executor.move(trajectory)
    state = planner.state()
    checked_gap(executor, state, minimum_m, report, "retreat")
    if lift is not None:
        executor.move(planner.segment("lift", lift, state))
        state = planner.state()
        checked_gap(executor, state, minimum_m, report, "lift")
    return state


def plan_transfer(planner, state, route, clearance_m, report):
    """Check delivery from the lifted state, keeping the release point fixed.

    Try the nominal waypoint first, then approach the drop zone at the pickup
    lift height. Both transport and lowering must pass collision checks.
    """
    for reduction in (0., clearance_m):
        above = offset(route.above, (0., 0., -reduction))
        try:
            trajectory = planner.segment("transfer", above, state)
            planner.segment("place", route.placed, planner.endpoint(state, trajectory), preflight=True)
        except NoPlan:
            if reduction or clearance_m <= 0. or clearance_m >= route.above[2, 3] - route.placed[2, 3]:
                raise
            continue
        report["transfer_lowering_m"] = reduction
        return trajectory, above


def release_transform(center, destination, yaw):
    """Turn about the payload center and map it to the requested destination XY."""
    delta = np.eye(4)
    delta[:3, :3] = Rotation.from_euler("z", yaw, degrees=True).as_matrix()
    delta[:2, 3] = destination - delta[:2, :2] @ center
    return delta


def transfer_options(route, center, radius, clearance):
    """Search the center first, then bounded offsets, keeping the object upright."""
    inward = -center / max(np.linalg.norm(center), 1e-9)
    side = np.array([-inward[1], inward[0]])
    height = route.above[2, 3] - route.placed[2, 3]
    for direction in (np.zeros(2), inward, side, -side, -inward):
        destination = center + radius * direction
        for yaw in (0, -30, 30, -60, 60, -90, 90, -120, 120, -150, 150, 180):
            delta = release_transform(center, destination, yaw)
            placed = delta @ route.placed
            for drop in dict.fromkeys((0., clearance, height / 3)):
                if drop < height:
                    above = offset(delta @ route.above, (0., 0., -drop))
                    yield replace(route, above=above, placed=placed), destination, yaw, drop


def flexible_delivery(planner, state, route, center, radius, clearance, report):
    """Compare joint travel for feasible transfer and lowering paths before moving.

    Geometric rejections may change the release yaw, waypoint height and XY
    within the goal. Communication failures always propagate. The evaluator
    continues to score the original center independently.
    """
    rows = report["delivery_options"] = []
    best = None
    feasible = 0
    for option, destination, yaw, drop in transfer_options(route, center, radius, clearance):
        row = dict(xy_m=destination.tolist(), yaw_deg=yaw, lowering_m=float(drop))
        rows.append(row)
        try:
            travel = planner.segment("transfer", option.above, state, preflight=True)
            end = planner.endpoint(state, travel)
            lower = planner.segment("place", option.placed, end, preflight=True)
        except NoPlan as exc:
            row["rejection"] = str(exc)
            continue
        length = sum(np.linalg.norm(np.diff(joint_path(start, path, path.joint_names), axis=0),
                                    axis=1).sum() for start, path in ((state, travel), (end, lower)))
        row["joint_travel_rad"] = float(length)
        if best is None or length < best[0]:
            best = length, travel, option, row
        feasible += 1
        if feasible == 3:
            break
    if best is None:
        raise NoPlan("No checked transfer and release in the placement region.", "delivery")
    _, travel, selected, row = best
    row["selected"] = True
    report.update(transfer_lowering_m=row["lowering_m"], release_xy_m=row["xy_m"],
                  release_yaw_deg=row["yaw_deg"])
    return travel, selected.above, selected.placed
