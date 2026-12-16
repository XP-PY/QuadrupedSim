"""Pair front and rear LiDAR messages by acquisition time without a ROS clock."""

from math import isfinite


DEFAULT_PAIR_TOLERANCE_MS = 1.0


def stamp_ns(stamp):
    """Return a ROS timestamp in integer nanoseconds."""
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class ScanPairs:
    """Match each scan to the nearest buffered scan from the other LiDAR."""

    def __init__(self, depth=5, *, tolerance_ms=DEFAULT_PAIR_TOLERANCE_MS):
        """Start with an empty per-sensor buffer and an inclusive time window.

        Args:
            depth: Maximum number of unmatched scans stored per LiDAR.
            tolerance_ms: Maximum absolute header skew in milliseconds. Zero
                requires identical timestamps.
        """
        if type(depth) is not int or depth < 1:
            raise ValueError("Scan depth must be a positive integer.")
        if type(tolerance_ms) not in (int, float) or not isfinite(tolerance_ms) or tolerance_ms < 0:
            raise ValueError("pair_tolerance_ms must be finite and nonnegative.")
        self.tolerance_ns = round(tolerance_ms * 1_000_000)
        self._depth = depth
        self._pending = {"front": {}, "rear": {}}
        self._last = {"front": None, "rear": None}

    def add(self, side, message):
        """Consume one scan and return a (front, rear) pair or None.

        Match immediately against available messages, breaking ties in favor of
        the earlier stamp. Each stream must advance past its own last match.
        The original messages and their acquisition timestamps stay intact.
        """
        stamp = stamp_ns(message.header.stamp)
        last = self._last[side]
        if last is not None and stamp <= last:
            return None

        other = "rear" if side == "front" else "front"
        candidates = self._pending[other]
        nearest = min(candidates, key=lambda t: (abs(t - stamp), t), default=None)
        if nearest is None or abs(nearest - stamp) > self.tolerance_ns:
            pending = self._pending[side]
            pending.setdefault(stamp, message)
            if len(pending) > self._depth:
                del pending[min(pending)]
            return None

        match = candidates[nearest]
        for sensor, used in ((side, stamp), (other, nearest)):
            self._last[sensor] = used
            self._pending[sensor] = {
                t: scan for t, scan in self._pending[sensor].items() if t > used
            }
        return (message, match) if side == "front" else (match, message)
