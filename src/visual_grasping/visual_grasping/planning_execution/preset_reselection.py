"""Replace an invalidated preset using the existing registration and a stopped arm."""

import numpy as np

from .candidate_checks import foreground_clear, grasp_options, lowest_finger_z
from .control_strategies.feedback import Pick, pose_error
from .planner import NoPlan
from .preset_refinement import ContactCheck, refined_options


def candidate_record(index, candidate, opening, change=None):
    """Describe the selected row and its reference TCP before tracking corrections."""
    return {
        "index": index, "score": candidate.score, "source": candidate.source,
        "planned_tcp": candidate.pose.tolist(), "opening_m": opening,
        "adjustment": change, "approach_m": candidate.approach_m,
        "initial_tcp": candidate.pose.tolist(),
    }


def alternatives(ctx, current, candidates, observation, excluded, contact, event):
    """Rank other library rows that clear the support at both estimates.

    All seed TCPs remain in the first observation's frame. Apply the current
    object motion once for planning and keep the seed for future tracking.
    """
    delta = current.mesh.transform @ np.linalg.inv(ctx.pick.mesh.transform)
    support = ctx.config["support_z_m"]

    def checked(candidate, gap, pregrasp):
        """Check the seed and tracked pose of the same object-relative TCP."""
        seed = Pick(candidate, pregrasp, ctx.pick.center_m, ctx.pick.size_m, ctx.pick.mesh)
        moved = seed.moved(delta, current.candidate.stamp_ns)
        height = min(lowest_finger_z(p.candidate.pose, gap, ctx.tool) for p in (seed, moved)) - support
        if height < 0.002:
            return None
        if not all(foreground_clear(ctx.background, p.candidate.pose, p.pregrasp, ctx.tool, support, gap)
                   for p in (seed, moved)):
            return None
        return seed, moved, float(height)

    ranked = []
    for index, candidate, gap, pregrasp in grasp_options(
        candidates, ctx.pick.center_m, observation, ctx.tool, ctx.config
    ):
        if index in excluded:
            continue
        pair = checked(candidate, gap, pregrasp)
        if pair is None:
            continue
        seed, moved, height = pair
        # Preserve at most one extra clearance margin before favoring small wrist turns.
        _, turn = pose_error(current.pregrasp, moved.pregrasp)
        ranked.append((-min(height, 0.004), turn, index, seed, moved))
    event["clear_originals"] = len(ranked)
    for _, _, index, seed, moved in sorted(ranked, key=lambda item: item[:3]):
        if contact.feasible(seed.candidate):
            yield index, seed, moved, None
        else:
            event["rejected"].append(f"{index}: CAD contact check failed")
    if not ctx.config.get("preset_refinement", {}).get("enabled"):
        return
    for index, candidate, gap, pregrasp, change in refined_options(
        candidates, ctx.pick.center_m, observation, ctx.tool, ctx.config, contact, event, excluded
    ):
        pair = checked(candidate, gap, pregrasp)
        if pair is not None:
            yield index, pair[0], pair[1], change


def switch_preset(ctx, error, candidates, observation, scene, validate_path, observer):
    """Preflight a replacement against the current scene, then set its opening.

    Args:
        ctx: Stopped closed-loop approach with a live CAD registration.
        error: Pre-descent rejection carrying the latest accepted pose.
        candidates: Original ordered library TCPs in the seed planning frame.
        observation: First frame used to generate the candidate list.
        scene: MJCF file used to load the registered CAD.
        validate_path: Check travel, insertion and transport without executing.
        observer: Optional visualizer for the new selection.

    Returns:
        The replacement in the seed frame, ready for fresh tracking.

    Raises:
        NoPlan: No other validated grasp is feasible from the measured state.
        RuntimeError: The requested jaw opening cannot be established.
    """
    current = error.pick
    report = ctx.report
    history = report.setdefault("reselections", [])
    event = {
        "from_index": report["candidate"]["index"], "to_index": None,
        "stamp_ns": current.candidate.stamp_ns,
        "clearance_m": float(lowest_finger_z(current.candidate.pose, ctx.opening, ctx.tool)
                             - ctx.config["support_z_m"]),
        "reason": error.reason, "message": str(error),
        "seed_tcp": ctx.pick.candidate.pose.tolist(), "rejected": [],
    }
    history.append(event)
    excluded = {entry["from_index"] for entry in history}
    planner = ctx.planner
    target = current.world_object(planner.frame)
    planner.finger_contact(False)
    planner.apply(objects=[target])
    start = planner.state()
    actual = ctx.executor.measure(start)
    contact = ContactCheck(ctx.config["preset_mesh"], scene, ctx.tool, ctx.config["preset_seed"])
    for index, seed, moved, change in alternatives(
        ctx, current, candidates, observation, excluded, contact, event
    ):
        opening = seed.candidate.opening_m
        try:
            report["planning_attempts"] += 1
            planner.mark_candidate(index, change)
            planner.finger_contact(False)
            if abs(actual - opening) > 0.002:
                planner.check_opening_change(start, actual, opening, ctx.tool)
            planned = planner.with_opening(start, opening, ctx.tool)
            validate_path(planned, moved, target)
        except NoPlan as problem:
            event["rejected"].append(f"{index}: {problem}")
            continue
        planner.finger_contact(False)
        if abs(actual - opening) > 0.002:
            measured = ctx.executor.grip(opening)
            if abs(measured - opening) > 0.002:
                raise RuntimeError("Could not establish the replacement grasp opening.")
        report["candidate"] = candidate_record(index, seed.candidate, opening, change)
        report["candidate"]["planned_tcp"] = moved.candidate.pose.tolist()
        event["to_index"] = index
        event["adjustment"] = change
        event["new_clearance_m"] = float(
            lowest_finger_z(moved.candidate.pose, opening, ctx.tool) - ctx.config["support_z_m"]
        )
        if observer:
            observer.selected(moved.candidate)
        return seed
    raise NoPlan(f"{error} No remaining grasp passed validation (no alternative preset).",
                 "exhausted")
