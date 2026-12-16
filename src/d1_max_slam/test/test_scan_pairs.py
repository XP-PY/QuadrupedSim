"""Exercise LiDAR pairing with sensor headers independent of ROS transport."""

from types import SimpleNamespace
import unittest

from d1_max_slam.scan_pairs import ScanPairs


def scan(nanoseconds):
    """Construct a minimal message with an integer ROS header timestamp."""
    sec, nanosec = divmod(nanoseconds, 1_000_000_000)
    stamp = SimpleNamespace(sec=sec, nanosec=nanosec)
    return SimpleNamespace(header=SimpleNamespace(stamp=stamp))


class ScanPairsTest(unittest.TestCase):
    """Check bounded matching in both arrival orders and at nanosecond boundaries."""

    def test_inclusive_window(self):
        """Accept both signs of skew across a second boundary without float rounding."""
        t = 1_797_393_000_000_000_000
        for skew in (-1_000_001, -1_000_000, -38_147, 0, 38_147, 1_000_000, 1_000_001):
            for first, second in (("front", "rear"), ("rear", "front")):
                with self.subTest(skew=skew, first=first):
                    scans = {"front": scan(t - 1), "rear": scan(t - 1 + skew)}
                    pairs = ScanPairs()
                    self.assertIsNone(pairs.add(first, scans[first]))
                    pair = pairs.add(second, scans[second])
                    if abs(skew) <= 1_000_000:
                        self.assertIs(pair[0], scans["front"])
                        self.assertIs(pair[1], scans["rear"])
                    else:
                        self.assertIsNone(pair)

    def test_nearest_pending_and_tie(self):
        """Choose the nearest buffered timestamp and prefer the earlier one on a tie."""
        for target, index in ((100, 0), (150, 0), (190, 1)):
            pairs = ScanPairs()
            buffered = [scan(100), scan(200)]
            for item in reversed(buffered):
                self.assertIsNone(pairs.add("rear", item))
            self.assertIs(pairs.add("front", scan(target))[1], buffered[index])

    def test_missing_stale_and_duplicate(self):
        """Skip lost frames and never reuse an already matched header on either side."""
        pairs = ScanPairs()
        for stamp in (0, 0, 100_000_000):
            self.assertIsNone(pairs.add("front", scan(stamp)))
        self.assertIsNotNone(pairs.add("rear", scan(100_038_147)))
        self.assertIsNone(pairs.add("rear", scan(0)))
        self.assertIsNone(pairs.add("rear", scan(100_038_147)))
        self.assertIsNone(pairs.add("front", scan(100_000_000)))
        self.assertIsNone(pairs.add("front", scan(100_030_000)))
        self.assertIsNotNone(pairs.add("rear", scan(100_040_000)))

    def test_depth_and_exact_mode(self):
        """Evict the oldest unmatched scan and support exact pairing from time zero."""
        pairs = ScanPairs(depth=2, tolerance_ms=0)
        pairs.add("rear", scan(0))
        self.assertIsNotNone(pairs.add("front", scan(0)))
        for stamp in (3, 1, 2):
            pairs.add("front", scan(stamp))
        self.assertIsNone(pairs.add("rear", scan(1)))
        self.assertIsNotNone(pairs.add("rear", scan(2)))
        self.assertIsNotNone(pairs.add("rear", scan(3)))

    def test_invalid_settings(self):
        """Reject negative or nonfinite windows and empty buffers."""
        for value in (-1, float("nan"), float("inf"), True):
            with self.assertRaises(ValueError):
                ScanPairs(tolerance_ms=value)
        with self.assertRaises(ValueError):
            ScanPairs(depth=0)
