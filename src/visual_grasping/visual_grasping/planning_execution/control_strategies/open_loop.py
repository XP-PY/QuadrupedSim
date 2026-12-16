"""Execute the original MoveIt plan without further visual corrections."""


def execute(ctx, feedback):
    """Consume the prevalidated travel and insertion without starting a tracker."""
    travel, descend, carry = ctx.initial_plan
    ctx.stage("approach")
    ctx.executor.move(travel)
    ctx.stage("descent")
    ctx.executor.move(descend)
    return ctx.pick, carry
