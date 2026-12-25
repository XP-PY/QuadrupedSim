"""Dispatch the selected controller independently of the grasp generator."""

from functools import partial

from . import direct, mpc_control, open_loop, staged_closed_loop, visual_servoing
from ..planner import NoPlan
from .feedback import Approach, ClearanceError, Pick, RejectedPick, tracking


CONTROLLERS = {
    "open_loop": open_loop.execute,
    "staged_closed_loop": staged_closed_loop.execute,
    "visual_servoing": visual_servoing.execute,
    "hybrid_servoing": visual_servoing.execute,
    "full_servoing": visual_servoing.execute,
    "ik_interp": direct.execute,
    "curobo": direct.execute,
    "ik_interp_mpc": mpc_control.execute,
    "mpc": mpc_control.execute,
    "curobo_mpc": mpc_control.execute,
}

__all__ = ["Approach", "Pick", "execute_approach"]


def run_tracked(ctx, feedback, execute):
    """Switch a rejected preset only after exiting the active motion controller."""
    limit = ctx.config.get("preset", {}).get("max_reselections", 0)
    for attempt in range(limit + 1):
        try:
            return execute(ctx, feedback)
        except (ClearanceError, NoPlan) as error:
            if (ctx.reselect is None or attempt == limit
                    or ctx.report["stage"] not in ("approach", "servo")):
                raise
            # Planning may outlast the frame that triggered it. Never switch using
            # that stale pose or catch tracking errors from this stationary check.
            if isinstance(error, NoPlan):
                rejected = RejectedPick(feedback.stationary("reselect"), error.reason, str(error))
            else:
                rejected = error
            seed = ctx.reselect(ctx, rejected)
            if ctx.report["stage"] == "servo":
                ctx.stage("approach")
            feedback.pick = ctx.pick = seed
            feedback.log["seed_tcp"] = seed.candidate.pose.tolist()


def execute_approach(ctx, observation, target, scene, mesh, registration):
    """Run one strategy, restoring the default collision policy on failure."""
    strategy = ctx.config["control_strategy"]
    execute = CONTROLLERS[strategy]
    try:
        if strategy == "open_loop":
            if registration:
                registration[0].finish()
            return execute(ctx, None)
        with tracking(ctx, observation, target, scene, mesh, registration) as feedback:
            if strategy in ("curobo", "curobo_mpc"):
                from .curobo import Retargeter, worker

                with worker() as request:
                    corrector = Retargeter(ctx, feedback, request)
                    return run_tracked(ctx, feedback, partial(execute, corrector=corrector))
            return run_tracked(ctx, feedback, execute)
    except (Exception, KeyboardInterrupt):
        ctx.planner.finger_contact(False)
        raise
