"""Verify localization frames, launch profiles and tracking gates."""

from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock

import numpy as np
from scipy.spatial.transform import Rotation

from d1_max_slam.algorithms.fast_lio_localization.profile import (
    ORIGINAL, TRON2, sensor_transforms, topic_prefix, upstream_seed, validate_settings,
)
from d1_max_slam.localization import (
    TrackingState, base_twist, initial_pose, map_from_pcd, prior_map, read_profile, rigid_pose,
)


CONFIG = Path(__file__).resolve().parents[1] / "config"
PCD = b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n0 0 0\n"


class LocalizationConfigTest(unittest.TestCase):
    """Check the common experiment contract and the selected localization backend."""

    def test_prior_map_resolution(self):
        """Resolve relative paths against the profile and allow an explicit override."""
        with TemporaryDirectory() as folder:
            root = Path(folder)
            experiment = root / "profile.yaml"
            profile = {"map": {"path": "room.pcd", "frame": "building"}}
            path = root / "room.pcd"
            path.write_bytes(PCD)
            self.assertEqual(prior_map(profile, experiment), (path, "building"))
            profile["map"]["path"] = "missing.pcd"
            self.assertEqual(prior_map(profile, experiment, str(path)), (path, "building"))
            with self.assertRaises(ValueError):
                prior_map(profile, experiment)
            profile["odom_frame"] = "building"
            with self.assertRaises(ValueError):
                prior_map(profile, experiment, str(path))

    def test_wrong_maps(self):
        """Reject PCT exports and malformed or empty maps before starting ROS."""
        with TemporaryDirectory() as folder:
            root = Path(folder)
            for name, payload in (
                ("map.pct-source.pcd", PCD),
                ("empty.pcd", PCD.replace(b"POINTS 1", b"POINTS 0")),
                ("xy.pcd", PCD.replace(b"x y z", b"x y")),
                ("bad.pcd", b"bad"),
            ):
                with self.subTest(name=name), self.assertRaises(ValueError):
                    (root / name).write_bytes(payload)
                    prior_map({"map": {"path": name}}, root / "profile.yaml")

    def test_initial_pose(self):
        """Accept XYZW or topic initialization and reject non-rigid manual guesses."""
        self.assertIsNone(initial_pose({"mode": "topic"}))
        for xyz, quat in (([1, 2, np.inf], [0, 0, 0, 1]), ([0, 0, 0], [0, 0, 0, 0]),
                          ([0, 0], [0, 0, 0, 1]), ([0, 0, 0], [1, 0, 0, 1])):
            with self.assertRaises(ValueError):
                initial_pose({"mode": "manual", "position": xyz, "orientation": quat})

    def test_profiles(self):
        """Use the upstream scan contract and matching map calibration by default."""
        self.assertNotEqual(topic_prefix(ORIGINAL), topic_prefix(TRON2))
        for algorithm, other in ((ORIGINAL, TRON2), (TRON2, ORIGINAL)):
            settings = read_profile(CONFIG / f"algorithms/{algorithm}.yaml")
            validate_settings(settings, algorithm)
            with self.assertRaises(ValueError):
                validate_settings(settings, other)
            for suffix in ("", "_robot"):
                experiment = read_profile(CONFIG / f"experiments/{algorithm}{suffix}.yaml")
                self.assertEqual((experiment["task"], experiment["algorithm"], experiment["lidar"]),
                                 ("localization", algorithm, "front"))
                self.assertIsNotNone(initial_pose(experiment["initial_pose"]))
                sensor_transforms(CONFIG / "algorithms" / settings["sensor_config"], experiment["source"],
                                  CONFIG / "calibration/d1_max_lidar.yaml", experiment["base_frame"])
        settings = read_profile(CONFIG / "algorithms/tron2_localization.yaml")
        settings["watchdog"]["correction_timeout_s"] = 1.0
        with self.assertRaises(ValueError):
            validate_settings(settings)
        settings["watchdog"]["correction_timeout_s"] = 6.0
        settings["lio"]["pcd_save"]["pcd_save_en"] = True
        with self.assertRaises(ValueError):
            validate_settings(settings)


class LocalizationTransformsTest(unittest.TestCase):
    """Exercise full 3D extrinsics including LiDAR pitch and the forward lever arm."""

    def test_mount_and_map_origin(self):
        """Return the first base to identity and round-trip a nonplanar seed."""
        with TemporaryDirectory() as folder:
            path = Path(folder) / "map.pcd"
            trajectory = path.with_name("odometry.tum")
            for sensor in ("simulation", "robot"):
                _, imu_from_base = sensor_transforms(
                    CONFIG / "algorithms/fast_lio.yaml", sensor,
                    CONFIG / "calibration/d1_max_lidar.yaml", "base_link",
                )
                np.testing.assert_allclose(map_from_pcd({"origin": "pcd"}, path, imu_from_base), np.eye(4))
                np.testing.assert_allclose(imu_from_base[:3, 3],
                                           [-0.0377, 0, -0.4043] if sensor == "simulation"
                                           else [0, 0.0377, 0.4043])
                trajectory.write_text("# timestamp xyz xyzw\n1 2 3 4 0 0 1 0\n")
                public = map_from_pcd({"origin": "first_base"}, path, imu_from_base)
                first = rigid_pose([2, 3, 4], [0, 0, 1, 0])
                np.testing.assert_allclose(public @ first @ imu_from_base, np.eye(4), atol=1e-8)
                guess = rigid_pose([1, -2, 5], Rotation.from_euler("xyz", [0.2, -0.1, 1.2]).as_quat())
                local = rigid_pose([2, 3, 1], Rotation.from_euler("z", 0.5).as_quat()) @ imu_from_base
                seed = upstream_seed(TRON2, public, guess, imu_from_base, local)
                np.testing.assert_allclose(public @ seed @ imu_from_base, guess, atol=1e-8)
                correction = upstream_seed(ORIGINAL, public, guess, imu_from_base, local)
                np.testing.assert_allclose(public @ correction @ local, guess, atol=1e-8)
                self.assertFalse(np.allclose(seed, correction))

    def test_missing_trajectory(self):
        """Refuse to guess the origin of an unaligned map."""
        with TemporaryDirectory() as folder:
            path = Path(folder) / "map.pcd"
            with self.assertRaises(ValueError):
                map_from_pcd({"origin": "first_base"}, path, np.eye(4))
            path.with_name("odometry.tum").write_text("0 0 0 0\n")
            with self.assertRaises(ValueError):
                map_from_pcd({"origin": "first_base"}, path, np.eye(4))

    def test_body_velocity(self):
        """Express both velocities in the current robot axes."""
        current = rigid_pose([1, 0, 0], Rotation.from_euler("z", np.pi / 2).as_quat())
        linear, angular = base_twist(np.eye(4), current, 0.5)
        np.testing.assert_allclose(linear, [0, -2, 0], atol=1e-8)
        np.testing.assert_allclose(angular, [0, 0, np.pi], atol=1e-8)
        with self.assertRaises(ValueError):
            base_twist(current, current, 0)


@unittest.skipUnless(find_spec("rclpy"), "Requires ROS 2 message types")
class LocalizationAdapterTest(unittest.TestCase):
    """Check the upstream ROS contracts without running a ROS graph."""

    def test_private_install(self):
        """Never fall back to the LimX binaries when the original is missing."""
        from d1_max_slam.algorithms.fast_lio_localization.launch import original_nodes

        with TemporaryDirectory() as directory:
            env = {"D1_SLAM_WS": directory, "LD_LIBRARY_PATH": "/ros/lib", "PYTHONPATH": "/ros/python"}
            with self.assertRaises(ValueError):
                original_nodes(env)
            root = Path(directory) / ORIGINAL
            folder = root / "install/fast_lio_localization/lib/fast_lio_localization"
            folder.mkdir(parents=True)
            for name in ("fastlio_mapping", "global_localization.py", "transform_fusion.py"):
                (folder / name).touch()
            binaries, child = original_nodes(env)
            self.assertEqual(binaries, folder)
            self.assertEqual(child["PYTHONPATH"], f"{root}/python:/ros/python")
            self.assertTrue(child["LD_LIBRARY_PATH"].startswith(f"{folder.parent}:"))
            self.assertEqual(env["LD_LIBRARY_PATH"], "/ros/lib")

    def test_seed_readiness(self):
        """Wait for a scan echo in the original and two subscribers in LimX."""
        from d1_max_slam.algorithms.fast_lio_localization.node import LocalizationAdapter

        node = Mock(algorithm=ORIGINAL, state=TrackingState(1, 6), last_scan=None)
        node.state.update_odom(10)
        node.seed_pub.get_subscription_count.return_value = 1
        self.assertFalse(LocalizationAdapter.ready_for_seed(node, 10))
        node.last_scan = 10
        self.assertTrue(LocalizationAdapter.ready_for_seed(node, 10))
        node.state.update_odom(12)
        self.assertFalse(LocalizationAdapter.ready_for_seed(node, 12))
        node.algorithm = TRON2
        self.assertFalse(LocalizationAdapter.ready_for_seed(node, 12))
        node.seed_pub.get_subscription_count.return_value = 2
        self.assertTrue(LocalizationAdapter.ready_for_seed(node, 12))

    def test_cloud_correction(self):
        """Apply the upstream correction exactly once and restore the XYZ row stride."""
        from sensor_msgs.msg import PointCloud2
        from d1_max_slam.algorithms.fast_lio_localization.node import LocalizationAdapter

        node = Mock(map_frame="map", map_from_pcd=np.eye(4), map_from_odom=np.eye(4))
        node.map_from_pcd[0, 3] = 1
        node.map_from_odom[0, 3] = 3
        node.state.seed = 0
        for algorithm, x in ((ORIGINAL, 1), (TRON2, 3)):
            node.algorithm = algorithm
            cloud = PointCloud2(height=1, width=1, point_step=12, data=np.array([x, 2, 3], "<f4").tobytes())
            LocalizationAdapter.on_cloud(node, cloud)
            self.assertEqual((cloud.header.frame_id, cloud.row_step), ("map", 12))
            np.testing.assert_equal(np.frombuffer(cloud.data, dtype="<f4"), [4, 2, 3])


class TrackingTest(unittest.TestCase):
    """Ensure stale results never reopen the public stream after a reset."""

    def test_reseed(self):
        """Discard delayed corrections and wait for a new upstream registration."""
        state = TrackingState(1, 6)
        state.update_odom(10)
        self.assertEqual(state.status(10), "waiting_initial_pose")
        self.assertFalse(state.accept(10, 10))
        state.seed = 10
        self.assertEqual(state.status(10), "initializing")
        self.assertTrue(state.accept(10.2, 10.3))
        self.assertEqual(state.status(10.3), "tracking")
        state.reset()
        state.seed = 10.4
        self.assertFalse(state.accept(10.3, 10.5))
        self.assertEqual(state.status(10.6), "initializing")
        state.update_odom(17)
        self.assertEqual(state.status(17), "lost")
        self.assertTrue(state.accept(17, 17))
        self.assertEqual(state.status(17), "tracking")

    def test_timeouts(self):
        """Require fresh odometry and fresh ICP even when one stream continues."""
        state = TrackingState(1, 6)
        state.update_odom(0)
        state.seed = 0
        self.assertTrue(state.accept(0, 0))
        self.assertEqual(state.status(1.1), "lost")
        self.assertFalse(state.accept(1.2, 1.2))
        state.update_odom(2)
        self.assertNotEqual(state.status(2), "tracking")
        self.assertTrue(state.accept(2.1, 2.1))
        for instant in range(3, 10):
            state.update_odom(instant)
        self.assertEqual(state.status(9), "lost")
        self.assertFalse(state.accept(2.1, 9))
        self.assertTrue(state.accept(9, 9))
        self.assertEqual(state.status(9), "tracking")
