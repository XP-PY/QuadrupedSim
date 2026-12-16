"""Verify that project-side exports preserve upstream KISS registration."""

from importlib.util import find_spec
from pathlib import Path
import unittest

import numpy as np


@unittest.skipUnless(find_spec("kiss_slam"), "Requires the KISS-SLAM Python dependencies")
class KissSessionTest(unittest.TestCase):
    """Compare the D1 Max adapter against the installed KISS implementation."""

    def test_upstream_registration(self):
        """Match native poses with untimed, constant-time and rolling scans."""
        from kiss_icp.kiss_icp import KissICP
        from kiss_slam.slam import KissSLAM

        from d1_max_slam.algorithms.kiss.slam_session import SlamSession

        config = Path(__file__).resolve().parents[1] / "config/algorithms/kiss.yaml"
        session = SlamSession(config)
        self.addCleanup(session.close)
        self.assertIs(type(session.backend.odometry), KissICP)
        self.assertIs(session.backend.compute_closures.__func__, KissSLAM.compute_closures)
        self.assertIsNone(session.backend.odometry.config.adaptive_threshold.fixed_threshold)
        self.assertTrue(session.deskew)
        reference = KissSLAM(session.config)
        xyz = np.random.default_rng(42).uniform(-4, 4, (5000, 3))
        for index in range(6):
            frame = xyz - [index * 0.04, 0.0, 0.0]
            times = np.linspace(-0.1, 0.0, len(frame)) if index >= 2 else np.empty(0)
            reference.process_scan(frame, times)
            if index == 1:
                times = np.zeros(len(frame))
            scan = np.column_stack((frame, times)) if times.size else frame
            pose = session.process(scan, (index + 1) * 100_000_000)
            np.testing.assert_allclose(pose, reference.local_map_graph.last_local_map.endpose, atol=1e-7)
        self.assertEqual(session.timed_scans, 4)
        self.assertEqual(len(session.scan_map.scans), 2)
