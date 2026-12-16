"""Check Airy timing, measurement errors and control experiments without ROS."""

import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from d1_max_slam.acquisition import Acquisition, CHANNELS, COLUMNS, firing_order


_FRONT = "rslidar_head"
_REAR = "rslidar_tail"
_FRAMES = (_FRONT, _REAR)
_COUNT = CHANNELS * COLUMNS
_LIMITS = (0.1, 60.0)


class AcquisitionTest(unittest.TestCase):
    """Exercise complete sweeps with known ray identifiers and hit distances."""

    def setUp(self):
        """Build a scan of unit directions with distinct, increasing hit ranges."""
        self.rays = np.tile([1.0, 0.0, 0.0], (_COUNT, 1))
        self.ranges = np.linspace(1.0, 20.0, _COUNT)

    def test_firing_order_and_midpoint_poses(self):
        """Preserve column order and per-column times across uneven batch splits."""
        rays = np.arange(_COUNT * 3).reshape(CHANNELS, COLUMNS, 3)
        ordered = firing_order(rays)
        np.testing.assert_array_equal(ordered[:CHANNELS], rays[:, 0])
        for steps in (7, 60, 900):
            acq = Acquisition(dict(sweep_duration_s=0.1, sweep_steps=steps), 10, _FRAMES)
            sectors = [sector for batch in acq.batches(ordered, 4) for sector in batch]
            self.assertEqual(len(sectors), steps)
            np.testing.assert_array_equal(np.concatenate([r for _, r in sectors]), ordered)
            start = 0
            for offset, sector in sectors:
                end = start + len(sector) // CHANNELS
                self.assertAlmostEqual(offset, acq.column_times[start:end].mean())
                start = end
            points = acq.measure(_FRONT, self.rays, self.ranges, _LIMITS)
            np.testing.assert_allclose(points[:, 3], np.linspace(-0.1, 0, COLUMNS).repeat(CHANNELS))

    def test_time_alignment_after_losses(self):
        """Use the original firing index even for misses, dropped blocks and rear lead."""
        settings = dict(sweep_duration_s=0.1, rear_advance_s=0.01, drop_probability=0.2,
                        block_drop_probability=0.4, block_columns=7)
        acq = Acquisition(settings, 10, _FRAMES)
        ranges = self.ranges.copy()
        ranges[::3] = -1
        points = acq.measure(_REAR, self.rays, ranges, _LIMITS)
        index = np.searchsorted(self.ranges, points[:, 0])
        self.assertTrue(np.all(index % 3))
        self.assertTrue(0.2 < len(points) / _COUNT < 0.45)
        np.testing.assert_allclose(points[:, 3], acq.column_times[index // CHANNELS] - 0.01)

    def test_independent_reproducible_streams(self):
        """Keep the same noise samples and loss mask when switching other effects."""
        settings = dict(seed=42, range_std_m=0.01, drop_probability=0.2,
                        block_drop_probability=0.1, block_columns=6, sweep_duration_s=0.1)

        def scan(profile, frame=_FRONT):
            """Start a fresh model and return its first scan."""
            acq = Acquisition(settings, 10, _FRAMES, profile)
            return acq.measure(frame, self.rays, self.ranges, _LIMITS)

        complete = scan("default")
        np.testing.assert_array_equal(complete, scan("default"))
        indices = np.searchsorted(self.ranges, scan("dropout")[:, 0])
        np.testing.assert_array_equal(complete[:, :3], scan("noise")[indices])
        self.assertFalse(np.array_equal(complete, scan("default", _REAR)))
        np.testing.assert_array_equal(scan("clean")[:, 0], self.ranges)

    def test_radial_noise(self):
        """Check near and far standard deviations without changing the beam direction."""
        acq = Acquisition(dict(range_std_m=0.01, range_std_per_m=0.002), 10, _FRAMES)
        directions = np.tile([0.6, 0.8, 0.0], (_COUNT, 1))
        ranges = np.repeat([2.0, 25.0], _COUNT // 2)
        points = acq.measure(_FRONT, directions, ranges, _LIMITS)
        residuals = (np.linalg.norm(points, axis=1) - ranges).reshape(2, -1)
        np.testing.assert_allclose(residuals.mean(axis=1), 0, atol=0.001)
        np.testing.assert_allclose(residuals.std(axis=1), np.hypot(0.01, [0.004, 0.05]), rtol=0.025)
        np.testing.assert_allclose(points[:, 0] * 4, points[:, 1] * 3)

    def test_block_loss_and_empty_scan(self):
        """Lose complete blocks of columns and handle a sweep with no valid hits."""
        acq = Acquisition(dict(block_drop_probability=0.5, block_columns=6), 10, _FRAMES)
        xyz = acq.measure(_FRONT, self.rays, self.ranges, _LIMITS)
        indices = np.searchsorted(self.ranges, xyz[:, 0])
        _, counts = np.unique(indices // (6 * CHANNELS), return_counts=True)
        self.assertTrue(0 < len(counts) < COLUMNS // 6)
        self.assertTrue(np.all(counts == 6 * CHANNELS))
        acq = Acquisition(dict(sweep_duration_s=0.1, drop_probability=1.0), 10, _FRAMES)
        self.assertEqual(acq.measure(_FRONT, self.rays, self.ranges, _LIMITS).shape, (0, 4))

    def test_range_gates(self):
        """Reject invalid raw hits and measurements pushed beyond the physical range."""
        acq = Acquisition(dict(range_std_m=0.01), 10, _FRAMES)
        ranges = np.resize([-1, 0, 0.09, 0.1, 60, 60.01], _COUNT)
        points = acq.measure(_FRONT, self.rays, ranges, _LIMITS)
        self.assertTrue(np.all((points[:, 0] >= 0.1) & (points[:, 0] <= 60)))
        self.assertAlmostEqual(len(points) / _COUNT, 1 / 6, delta=0.01)

    def test_timing_control_and_manual_history(self):
        """Distinguish frozen acquisition from interpolation through a moving sweep."""
        settings = dict(sweep_duration_s=0.1, rear_advance_s=0.01)
        frozen = Acquisition(settings, 10, _FRAMES, "timing")
        moving = Acquisition(settings, 10, _FRAMES, "motion")
        self.assertFalse(frozen.distort)
        self.assertTrue(moving.distort)
        self.assertTrue(frozen.timed)
        for t in np.arange(0, 0.21, 0.01):
            quat = Rotation.from_euler("z", t).as_quat(scalar_first=True)
            moving.remember(t, np.r_[2 * t, 0, 0, quat])
        query = np.array([0.09, 0.145, 0.2])
        poses = moving.manual_poses(query)
        np.testing.assert_allclose(poses[:, 0], 2 * query)
        np.testing.assert_allclose(poses[:, 6], np.sin(query / 2))

    def test_invalid_configuration(self):
        """Reject nonphysical ranges, probabilities, timing and invalid grouping."""
        for settings in (dict(seed=-1), dict(drop_probability=1.1), dict(block_columns=0),
                         dict(block_drop_probability=-0.1), dict(range_std_per_m=np.nan),
                         dict(sweep_duration_s=0.11), dict(sweep_steps=901),
                         dict(rear_advance_s=-1), dict(motion_distortion="false")):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                Acquisition(settings, 10, _FRAMES)
