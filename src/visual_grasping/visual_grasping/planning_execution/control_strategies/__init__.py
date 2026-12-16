"""Dispatch the selected controller independently of the grasp generator."""

from . import open_loop, staged_closed_loop, visual_servoing
from .feedback import Approach, Pick, tracking


CONTROLLERS = {
    "open_loop": open_loop.execute,
    "staged_closed_loop": staged_closed_loop.execute,
    "visual_servoing": visual_servoing.execute,
}

__all__ = ["Approach", "Pick", "execute_approach"]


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
            return execute(ctx, feedback)
    except (Exception, KeyboardInterrupt):
        ctx.planner.finger_contact(False)
        raise
