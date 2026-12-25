"""Exercise the fixed-frame and time matching rules of the MVSim localization benchmark."""

from importlib.util import find_spec
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


SCRIPTS = Path(__file__).resolve().parents[3] / "scripts/d1_max_slam"


@unittest.skipUnless(find_spec("rosbag2_py") and find_spec("rclpy"), "Requires the SLAM evaluation environment")
class MVSimBenchmarkTest(unittest.TestCase):
    """Check scoring without starting a ROS graph or downloading scene assets."""

    @classmethod
    def setUpClass(cls):
        """Import the benchmark like the standalone command."""
        with patch.object(sys, "path", [str(SCRIPTS), *sys.path]):
            import benchmark_localization

        cls.bench = benchmark_localization

    def test_bias_survives_fixed_frame_scoring(self):
        """An offset removed by SLAM alignment must remain in the localization result."""
        truth = {i * self.bench.SCAN_NS: (np.array([i, 0, 0]), Rotation.identity()) for i in range(1, 21)}
        estimates = {t: (p + [0, 3, 4], r) for t, (p, r) in truth.items()}
        scores = self.bench.scan_scores(truth, estimates)
        self.assertAlmostEqual(scores["benchmark"]["ate_rmse_m"], 0)
        self.assertAlmostEqual(scores["fixed_frame"]["position_rmse_m"], 5)
        self.assertEqual(scores["fixed_frame"]["position_xyz_rmse_m"], [0, 3, 4])
        self.assertEqual(scores["largest_step_m"], scores["truth_step_at_largest_step_m"])
        self.assertEqual(scores["benchmark"]["rpe_1s_pairs"], 10)

    def test_original_local_origin(self):
        """Account for the original localizer's tilted IMU at a nonzero starting yaw."""
        start = np.array([2, 3, -0.1])
        yaw = Rotation.from_euler("z", 1.2)
        origin = self.bench.local_origin(self.bench.ORIGINAL, start, yaw)
        base = self.bench.compose(origin, (np.array([-0.0377, 0, -0.4043]), Rotation.from_euler("y", -np.pi / 2)))
        np.testing.assert_allclose(base[0], start, atol=1e-8)
        self.assertAlmostEqual((base[1] * yaw.inv()).magnitude(), 0)

    def test_correction_step(self):
        """Compare a jump to the true movement at the same pair of consecutive scans."""
        tick = self.bench.SCAN_NS
        truth = {i * tick: (np.zeros(3), Rotation.identity()) for i in (1, 2, 3)}
        estimates = {**truth, 3 * tick: (np.array([1.5, 0, 0]), Rotation.identity())}
        scores = self.bench.scan_scores(truth, estimates)
        self.assertEqual(scores["largest_step_m"], 1.5)
        self.assertEqual(scores["largest_step_at_s"], 0.3)
        self.assertEqual(scores["truth_step_at_largest_step_m"], 0)

    def test_scan_timing_and_outages(self):
        """Keep end-of-sweep rounding separate from genuine missing observations."""
        tick = self.bench.SCAN_NS
        pose = (np.zeros(3), Rotation.identity())
        truth = {i * tick: pose for i in range(1, 16)}
        raw = {i * tick - 1: pose for i in range(1, 16) if i != 8}
        raw[8 * tick + 2_000_000] = pose
        scores = self.bench.scan_scores(truth, self.bench.scan_poses(raw))
        self.assertEqual(scores["benchmark"]["matched_poses"], 14)
        self.assertEqual(scores["benchmark"]["rpe_1s_pairs"], 0)
        self.assertEqual(scores["benchmark"]["longest_estimate_gap_s"], 0.1)
        self.assertEqual(self.bench.scan_scores(truth, {})["benchmark"]["trajectory_coverage"], 0)
        with self.assertRaises(ValueError):
            self.bench.scan_poses({tick: pose, tick - 1: pose})

    def test_common_map_origin(self):
        """Respect the offset and heading between the two independently started routes."""
        with TemporaryDirectory() as directory:
            root = Path(directory) / "office"
            root.mkdir()
            (root / "walk.gt_200hz.tum").write_text("0 3 4 0.75 0 0 1 0\n")
            (root / "spins.gt_200hz.tum").write_text("0 3 1 0 0 0 0 1\n")
            with patch.object(self.bench, "SCENES", root.parent):
                p, r = self.bench.start_pose("spins")
                walk, _ = self.bench.start_pose("walk")
            np.testing.assert_allclose(p - walk, [0, 3, 0])
            np.testing.assert_allclose(r.apply([1, 0, 0]), [-1, 0, 0], atol=1e-9)
            offset = (np.array([2.0, 0, 0]), Rotation.identity())
            np.testing.assert_allclose(self.bench.compose((p, r), offset)[0], p - [2, 0, 0])

    def test_stairwell_route(self):
        """Resolve mapping, localization and rescoring without any office assets."""
        with TemporaryDirectory() as directory:
            root = Path(directory)
            scene = root / "stairwell"
            scene.mkdir()
            (scene / "dog_floors.gt_200hz.tum").write_text("100 -13 0 0 0 0 0 1\n")
            folder = root / "map"
            folder.mkdir()
            self.assertEqual(self.bench.select_route("map", None, folder), "walk")
            self.assertEqual(self.bench.select_route("map", "stairwell", folder), "dog_floors")
            with patch.object(self.bench, "SCENES", root):
                start, rotation = self.bench.start_pose("dog_floors")
                np.testing.assert_allclose(start, -self.bench.front_offset())
                np.testing.assert_allclose(rotation.as_matrix(), np.eye(3))
                p, _ = self.bench.local_origin(self.bench.TRON2, start, rotation)
                np.testing.assert_allclose(p, 0)
                command = self.bench.experiment("dog_floors", folder)
                self.assertIn(f"scene_config:={scene / 'config.yaml'}", command)
                query = root / "dog_floors"
                query.mkdir()
                for algorithm in (self.bench.ORIGINAL, self.bench.TRON2):
                    command = self.bench.experiment("dog_floors", query, algorithm)
                    self.assertIn(f"scene_config:={scene / 'config.yaml'}", command)
                self.bench.experiment("dog_floors", query, self.bench.ORIGINAL, sensor_seed=44)
                self.assertEqual(yaml.safe_load((query / "lidar.yaml").read_text())["acquisition"]["seed"], 44)
                (folder / "stance.json").write_text('{"map_base_height_m":0.56,"replay_base_height_m":0.54}')
                self.bench.experiment("dog_floors", query, self.bench.ORIGINAL)
                profile = yaml.safe_load((query / "experiment.yaml").read_text())
                np.testing.assert_allclose(profile["initial_pose"]["position"], start - [0, 0, 0.02])
                self.assertEqual(self.bench.replay_height_offset("dog_floors", folder), 0)
            (folder / "metrics.json").write_text('{"scene": "stairwell", "route": "dog_floors"}')
            self.assertEqual(self.bench.select_route("map", None, folder), "dog_floors")
            self.assertEqual(self.bench.select_route("dog_floors", None, root / "dog_floors"), "dog_floors")
            with self.assertRaises(ValueError):
                self.bench.select_route("spins", None, root / "spins")
            with self.assertRaises(ValueError):
                self.bench.select_route("map", "office", folder)
            (folder / "metrics.json").write_text('{"route": "walk"}')
            with self.assertRaises(ValueError):
                self.bench.select_route("dog_floors", None, query)

    def test_missing_truth_packet(self):
        """Keep the complete 10 Hz denominator and verify all received truth against the route."""
        times = np.arange(61, dtype=np.int64) * 5_000_000
        source = np.zeros((len(times), 8))
        source[:, 1] = times / 1e9
        source[:, 3] = 0.75
        source[:, 7] = 1
        received = {t: (np.array([t / 1e9, 0, 0.56]), Rotation.identity()) for t in times[40::20]}
        truth, world = self.bench.route_truth(source, times, received)
        self.assertEqual(len(truth), 3)
        np.testing.assert_allclose(truth[times[20]][0], [0.1, 0, 0.56])
        np.testing.assert_allclose(world[0], [0, 0, 0.56])
        received[times[60]][0][1] = 1
        with self.assertRaises(ValueError):
            self.bench.route_truth(source, times, received)
        del received[times[60]]
        with self.assertRaises(ValueError):
            self.bench.route_truth(source, times, received)

    def test_fusion_tick(self):
        """Count repeated publications once without permitting a clock reset."""
        with TemporaryDirectory() as directory:
            path = Path(directory) / "pose.tum"
            path.write_text("1 0 0 0 0 0 0 1\n1 0 0 0 0 0 0 1\n2 1 0 0 0 0 0 1\n")
            poses, count = self.bench.published_poses(path)
            self.assertEqual((len(poses), count), (2, 3))
            path.write_text("2 1 0 0 0 0 0 1\n1 0 0 0 0 0 0 1\n")
            with self.assertRaises(ValueError):
                self.bench.published_poses(path)
