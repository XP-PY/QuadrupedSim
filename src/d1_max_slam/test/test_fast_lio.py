"""Verify Airy scan translation without importing ROS or the FAST-LIO estimator."""

from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np
import yaml

from d1_max_slam.algorithms.fast_lio.points import convert_scan


def cloud(records, stamp_ns):
    """Wrap a structured array as an organized PointCloud2 with padded rows."""
    sec, nanosec = divmod(stamp_ns, 1_000_000_000)
    stamp = SimpleNamespace(sec=sec, nanosec=nanosec)
    codes = {"f4": 7, "f8": 8, "u2": 4}
    fields = [
        SimpleNamespace(name=name, offset=offset, datatype=codes[dtype.str[1:]], count=1)
        for name, (dtype, offset) in records.dtype.fields.items()
    ]
    return SimpleNamespace(
        fields=fields, header=SimpleNamespace(stamp=stamp), point_step=records.itemsize,
        height=len(records), width=records.shape[1], row_step=records.strides[0] + 8,
        data=b"".join(row.tobytes() + bytes(8) for row in records),
        is_bigendian=records.dtype["x"].str.startswith(">"),
    )


class FastLioTest(unittest.TestCase):
    """Check time origins, point correspondence and the fixed sensor contracts."""

    def test_airy_packet(self):
        """Preserve epoch precision, ring and intensity across row padding and dropout."""
        stamp = 1_797_398_785_200_020_075
        for endian in ("<", ">"):
            dtype = np.dtype([
                ("x", "f4"), ("y", "f4"), ("z", "f4"), ("intensity", "f4"),
                ("ring", "u2"), ("timestamp", "f8"),
            ]).newbyteorder(endian)
            raw = np.zeros((2, 2), dtype=dtype)
            raw["x"] = [[1, np.nan], [3, 4]]
            raw["ring"] = [[95, 12], [5, 20]]
            raw["intensity"] = [[71, 0], [73, 74]]
            raw["timestamp"] = stamp / 1e9 + np.array([[0, np.nan], [0.10007, 0.042]])
            start, points = convert_scan(cloud(raw, stamp), "robot")
            self.assertEqual(start, stamp)
            np.testing.assert_array_equal(points["x"], [1, 4, 3])
            np.testing.assert_array_equal(points["ring"], [95, 20, 5])
            np.testing.assert_array_equal(points["intensity"], [71, 74, 73])
            np.testing.assert_allclose(points["time"], [0, 0.042, 0.10007], atol=3e-7)
            self.assertEqual(points.dtype["time"], np.dtype("<f4"))
            self.assertEqual(points.dtype["ring"], np.dtype("<u2"))

    def test_simulation_clock(self):
        """Preserve firing instants even for a first sweep at zero or missing columns."""
        raw = np.zeros((1, 3), dtype=[(name, "<f4") for name in ("x", "y", "z", "time")])
        for stamp, first in ((100_000_000, -0.1), (1_010_000_000, -0.085)):
            raw["time"] = [first, -0.042, 0.0]
            start, points = convert_scan(cloud(raw, stamp), "simulation")
            self.assertGreaterEqual(start, 0)
            np.testing.assert_allclose(
                start * 1e-9 + points["time"].astype(float),
                stamp * 1e-9 + raw["time"].ravel().astype(float), atol=1e-8, rtol=0,
            )
            self.assertGreater(points["time"][-1], 0)

    def test_invalid_time(self):
        """Reject missing, constant, nonfinite, incorrectly scaled or mismatched times."""
        raw = np.zeros((1, 2), dtype=[(name, "<f4") for name in ("x", "y", "z", "time")])
        for times in ((0, 0), (-0.1, np.nan), (0, 0.1), (-100, 0)):
            raw["time"] = times
            with self.assertRaises(ValueError):
                convert_scan(cloud(raw, 1_000_000_000_000), "simulation")
        message = cloud(raw, 1_000_000_000_000)
        message.fields.pop()
        for sensor in ("simulation", "robot"):
            with self.assertRaises(ValueError):
                convert_scan(message, sensor)

    def test_extrinsics(self):
        """Check transform direction against the simulated and recorded gravity axes."""
        path = Path(__file__).resolve().parents[1] / "config/algorithms/fast_lio.yaml"
        config = yaml.safe_load(path.read_text(encoding="utf-8"))
        for sensor, up in (("simulation", [-1, 0, 0]), ("robot", [0, 1, 0])):
            params = config[f"/fast_lio_{sensor}"]["ros__parameters"]
            rotation = np.reshape(params["mapping"]["extrinsic_R"], (3, 3))
            np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-8)
            self.assertAlmostEqual(np.linalg.det(rotation), 1.0)
            np.testing.assert_allclose(rotation @ [-1, 0, 0], up, atol=1e-8)
