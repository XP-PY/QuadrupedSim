"""Validate closure with timestamped finger loads independent of object identity."""

import math


class PadContact:
    """Check for sustained compression on both inner pad faces during one closure."""

    def __init__(self, options, report):
        """Use per-pad thresholds in newtons and report a single bounded contact history."""
        self.threshold = options["contact_force_n"]
        self.limit = options.get("contact_limit_n", 45.)
        self.hold_ns = round(options["contact_hold_s"] * 1e9)
        self.log = report["contact"] = dict(threshold_n=self.threshold, hold_ns=self.hold_ns)
        self.start_ns = self.last_ns = self.since_ns = None
        self.loads = (0., 0.)

    def begin(self, stamp_ns):
        """Require a live sensor and invalidate all contact evidence predating the command."""
        if not self.fresh(stamp_ns):
            raise RuntimeError("Missing or stale finger force feedback before closure.")
        self.start_ns = stamp_ns
        self.since_ns = None
        for key in ("first_stable_ns", "first_contact_ns", "arm_hold_ns", "completed_ns",
                    "gap_m", "force_n", "stamp_ns"):
            self.log.pop(key, None)
        self.log.update(command_ns=stamp_ns, peak_n=[0., 0.], samples=0, stable=False,
                        limit_n=self.limit)

    def fresh(self, now_ns):
        """Allow one clock update of skew, rejecting a stopped or reset sensor stream."""
        return self.last_ns is not None and -20_000_000 <= now_ns - self.last_ns <= 75_000_000

    def receive(self, message):
        """Accumulate a continuous interval of fresh, bilateral compressive force."""
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        loads = tuple(message.effort)
        if (list(message.name) != ["left_pad", "right_pad"] or len(loads) != 2
                or not all(math.isfinite(f) and f >= 0 for f in loads)):
            self.since_ns = self.last_ns = None
            return
        if self.last_ns is not None and stamp <= self.last_ns:
            return
        if self.last_ns is None or stamp - self.last_ns > 40_000_000:
            self.since_ns = None
        self.last_ns, self.loads = stamp, loads
        if self.start_ns is None or stamp <= self.start_ns:
            return
        self.log["samples"] += 1
        self.log["peak_n"] = [max(old, value) for old, value in zip(self.log["peak_n"], loads)]
        self.log.update(force_n=list(loads), stamp_ns=stamp)
        if max(loads) >= self.threshold:
            self.log.setdefault("first_contact_ns", stamp)
        if min(loads) < self.threshold:
            self.since_ns = None
        elif self.since_ns is None:
            self.since_ns = stamp
        self.log["stable"] = self.since_ns is not None and stamp - self.since_ns >= self.hold_ns
        if self.log["stable"]:
            self.log.setdefault("first_stable_ns", stamp)

    def check_load(self, now_ns):
        """Reject a stalled sensor or even a transient overload during the stroke."""
        if not self.fresh(now_ns):
            raise RuntimeError("Missing or stale finger force feedback during closure.")
        if max(self.log["peak_n"]) > self.limit:
            raise RuntimeError(f"Finger force exceeded the {self.limit:g} N per-pad limit.")

    def touched(self, now_ns):
        """Latch the first loaded pad without authorizing a lift on one-sided contact."""
        self.check_load(now_ns)
        return "first_contact_ns" in self.log

    def stable(self, now_ns):
        """Return whether both pads are still loaded after the configured dwell time."""
        return (self.fresh(now_ns) and self.since_ns is not None
                and self.last_ns - self.since_ns >= self.hold_ns)

    def verify(self, now_ns, gap_m, minimum_m):
        """Seal the closure record and distinguish an empty stroke from unstable contact."""
        self.log.update(completed_ns=now_ns, gap_m=gap_m, stable=self.stable(now_ns))
        self.start_ns = None
        if not self.fresh(now_ns) or not self.log["samples"]:
            raise RuntimeError("Missing or stale finger force feedback at closure.")
        self.check_load(now_ns)
        if not math.isfinite(gap_m) or gap_m <= minimum_m + .003:
            raise RuntimeError("The fingers closed to their empty-gripper limit.")
        if not self.log["stable"]:
            raise RuntimeError("The grasp lacks stable bilateral pad contact.")
