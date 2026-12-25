"""Decide whether to retry a stopped approach or reject the active preset."""

from .feedback import PauseApproach, pose_error


def approach_budget(options, duration):
    """Bound the total seconds allowed for a grasp, including all its replans."""
    timing = options["adaptive_timeout"]
    return min(timing["maximum_s"], max(options["timeout_s"], timing["duration_scale"] * duration))


class ReferenceProgress:
    """Detect a reference that fails to advance by one tick within a wall-time window."""

    def __init__(self, now, options):
        """Start an independent progress window for the new path."""
        self.started = now
        self.position = 0.
        self.tick = options["step_s"]
        self.window = options["adaptive_timeout"]["stall_s"]

    def stalled(self, now, progress, duration):
        """Refresh on progress and leave final alignment to its own completion check."""
        if progress >= duration or progress - self.position >= self.tick:
            self.started, self.position = now, progress
            return False
        return now - self.started >= self.window


class ApproachRetries:
    """Compare consecutive geometric interruptions within one grasp attempt."""

    GEOMETRIC = {"endpoint_ik", "command_ik", "horizon", "closure_sweep"}

    def __init__(self, ctx, options, phase):
        """Start a fresh history only for a grasp that can still be replaced."""
        self.options = options
        self.previous = None
        self.enabled = (
            phase == "grasp" and options.get("reselect_on_stall", False)
            and ctx.config["control_strategy"] == "ik_interp_mpc"
            and ctx.config.get("grasp_generator") == "preset" and ctx.reselect is not None
            and len(ctx.report.get("reselections", [])) < ctx.config["preset"]["max_reselections"]
        )
        self.ctx = ctx

    def interruption(self, phase, retry, error, goal):
        """Record the decision after the controller has stopped issuing commands.

        Args:
            phase: Active motion phase before any grasp switch.
            retry: Number of replans already used by this grasp.
            error: Latched motion failure or observation pause.
            goal: Nominal TCP goal of this reference, or None before planning.

        Returns:
            A report entry. Rejecting a grasp leaves the actual switch and all
            motion checks to the outer preset selection loop.
        """
        pause = isinstance(error, PauseApproach)
        kind = "pause" if pause else error.kind
        exhausted = retry >= self.options["max_replans"]
        decision = ("abort" if pause else "reject") if exhausted else "replan"
        entry = dict(phase=phase, reason=str(error), kind=kind, attempt=retry + 1,
                     candidate_index=self.ctx.report.get("candidate", {}).get("index"), decision=decision)
        previous, self.previous = self.previous, None
        if not self.enabled or kind not in self.GEOMETRIC or goal is None:
            return entry

        actual = self.ctx.measured_tcp()
        self.previous = (kind, actual, goal)
        entry.update(stopped_tcp=actual.tolist(), nominal_tcp=goal.tolist())
        if previous is None or previous[0] != kind:
            return entry

        # Hold the earlier reference fixed. A change in the pose estimate alone
        # must never be counted as physical progress by the arm.
        _, prior, reference = previous
        before = pose_error(prior, reference)
        after = pose_error(actual, reference)
        tolerances = self.options["position_tolerance_m"], self.options["rotation_tolerance_deg"]
        progressed = any(a - b >= limit or b <= limit < a
                         for a, b, limit in zip(before, after, tolerances))
        entry.update(progress_m=before[0] - after[0], progress_deg=before[1] - after[1])
        if not progressed and not exhausted:
            entry["decision"] = "reject_stalled"
        return entry
