"""Monitor each MoveIt segment and replan from a measured stop."""

from ..planner import NoPlan
from .feedback import PauseApproach, pose_error


class Retarget(RuntimeError):
    """Stop a valid trajectory because the object moved away from its goal."""


def execute(ctx, feedback):
    """Interrupt large shifts early and correct smaller errors at the pregrasp."""
    limits = feedback.limits
    log = feedback.log
    log["retargets"] = 0
    for retry in range(limits["max_replans"] + 1):
        log["replans"] = retry
        current = feedback.stationary("preplan")
        ctx.check_clearance(current)
        ctx.planner.finger_contact(False)
        ctx.planner.apply(objects=[current.world_object(ctx.planner.frame)])
        start = ctx.planner.state()
        if not feedback.aligned(ctx.measured_tcp(), current.pregrasp):
            travel = ctx.planner.segment("pregrasp", current.pregrasp, start,
                                         scale=limits.get("approach_scale"))

            def monitor():
                """Cancel a stale segment via the executor's monitored action interface."""
                measured = feedback.sample("moving")
                distance, angle = pose_error(current.pregrasp, measured.pregrasp)
                if distance > limits["interrupt_translation_m"] or angle > limits["interrupt_rotation_deg"]:
                    raise Retarget("Target moved outside the current approach corridor.")

            try:
                ctx.executor.move(travel, monitor=monitor)
            except Retarget:
                log["retargets"] += 1
                continue
            except PauseApproach:
                log["pauses"] += 1
                if retry == limits["max_replans"]:
                    raise RuntimeError("Tracking did not recover within the approach retry limit.")
                continue
        current = feedback.stationary("pregrasp")
        if not feedback.aligned(ctx.measured_tcp(), current.pregrasp):
            continue
        result = ctx.complete(feedback, current)
        if result:
            return result
    raise NoPlan("Pregrasp did not converge within the replan limit.", "alignment")
