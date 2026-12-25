"""Check dashboard sensor selection, data isolation and concurrent map export."""

import hashlib
from importlib.util import find_spec, module_from_spec, spec_from_file_location
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np


PACKAGE = Path(__file__).resolve().parents[1]
SCRIPTS = PACKAGE.parents[1] / "scripts/d1_max_slam"
SPEC = spec_from_file_location("mapping_session", SCRIPTS / "mapping_session.py")
session = module_from_spec(SPEC)
SPEC.loader.exec_module(session)
session.CONFIG = PACKAGE / "config"
with patch.object(sys, "path", [str(SCRIPTS), *sys.path]):
    from registered_map import FIELDS, RegisteredMap


def scan(ns, x_values):
    """Make a padded, big-endian PCL cloud with deliberately reordered fields."""
    records = np.zeros((len(x_values), 12), dtype=">f4")
    records[:, 2] = x_values
    records[:, 1] = 2
    records[:, 0] = 3
    records[:, 8:] = [9, 10, 11, 12]
    fields = [SimpleNamespace(name=name, datatype=7, offset=offset * 4, count=1)
              for name, offset in zip(FIELDS, [2, 1, 0, 8, 4, 5, 6, 9])]
    sec, nanosec = divmod(ns, 1_000_000_000)
    header = SimpleNamespace(frame_id="camera_init", stamp=SimpleNamespace(sec=sec, nanosec=nanosec))
    return SimpleNamespace(header=header, fields=fields, height=1, width=len(records),
                           point_step=48, is_bigendian=True, data=records.tobytes())


class MappingSettingsTest(unittest.TestCase):
    """Check data contracts without a ROS installation."""

    def test_selection(self):
        """Reject incompatible frontend inputs before any ROS launcher runs."""
        self.assertEqual(session.select_algorithms("compare", "front"), ("kiss_slam", "fast_lio"))
        self.assertEqual(session.select_algorithms("kiss_slam", "dual"), ("kiss_slam",))
        for mode, lidar in (("compare", "dual"), ("fast_lio", "dual"), ("kiss_slam", "rear"),
                            ("unknown", "front"), ([], "front")):
            with self.subTest(mode=mode, lidar=lidar), self.assertRaises(ValueError):
                session.select_algorithms(mode, lidar)

    @patch.dict(os.environ, D1_FAST_LIO_VARIANT="hku")
    def test_parameter_snapshots(self):
        """Give both estimators the same front sensor without rewriting their defaults."""
        with TemporaryDirectory() as root:
            kiss, fast = Path(root) / session.KISS, Path(root) / session.FAST
            params, _ = session.prepare_run(kiss, session.KISS, "front")
            profile = session.read_config(kiss / "experiment.yaml")
            self.assertEqual(profile["lidar"], "front")
            self.assertTrue((kiss / profile["lidar_extrinsics"]).is_file())
            preprocessing = session.read_config(params)["kiss_slam"]["ros__parameters"]["odometry"]["preprocessing"]
            self.assertEqual(preprocessing["max_range"], 30.0)
            self.assertFalse(preprocessing["deskew"])
            params, axes = session.prepare_run(fast, session.FAST, "front")
            self.assertEqual(session.read_config(fast / "experiment.yaml"),
                             {"source": "robot", "algorithm": "fast_lio", "lidar": "front"})
            settings = session.read_config(params)["/**"]["ros__parameters"]
            original = session.read_config(session.CONFIG / "algorithms/fast_lio_hku.yaml")
            defaults = original["/**"]["ros__parameters"]
            self.assertTrue(defaults["publish"]["map_en"] and defaults["pcd_save"]["pcd_save_en"])
            defaults["publish"]["map_en"] = False
            defaults["pcd_save"]["pcd_save_en"] = False
            self.assertTrue(settings["publish"]["scan_publish_en"])
            self.assertEqual(session.read_config(params), original)
            self.assertEqual(settings["common"]["imu_topic"], "/front_lidar/imu")
            np.testing.assert_allclose(axes @ axes.T, np.eye(3))
            self.assertFalse((fast / "kiss.yaml").exists())
            self.assertEqual(session.read_config(session.CONFIG / "experiments/kiss_slam_robot.yaml")["lidar"], "dual")

    @patch.dict(os.environ, D1_FAST_LIO_VARIANT="tron2")
    def test_tron2_snapshot(self):
        """Use native full-frame maps while sampling the web preview in memory."""
        with TemporaryDirectory() as root:
            path = Path(root)
            params, mount = session.prepare_run(path, session.FAST, "front")
            settings = session.read_config(params)["/**"]["ros__parameters"]
            self.assertTrue(settings["pcd_save"]["pcd_save_en"])
            self.assertFalse(settings["publish"]["map_en"])
            preview = RegisteredMap(path, np.eye(3), preview_only=True)
            preview.capture(scan(0, [1, 2]))
            self.assertFalse(preview.index.exists())
            self.assertFalse(preview.partial.exists())
            np.testing.assert_equal(preview.preview[:, 0], [1, 2])
            xyz, heading = session.preview_pose([1, 2, 3], session.Rotation.from_matrix(mount).as_quat(),
                                                np.eye(3), mount)
            self.assertAlmostEqual(heading, 0)
            self.assertEqual(xyz, [1, 2, 3])
            payload = b"SIZE 4 4 4\nCOUNT 1 1 1\nPOINTS 1\nDATA binary\n" + bytes(12)
            (path / "odometry.tum").write_text("1 0 0 0 0 0 0 1\n")
            (path / "map.pcd").write_bytes(payload)
            pct = path / "map.pct-source.pcd"
            pct.write_bytes(payload[:-1])
            with self.assertRaises(RuntimeError):
                session.check_export(path, session.FAST, dual_map=True)
            pct.write_bytes(payload)
            counts = session.check_export(path, session.FAST, dual_map=True)
            self.assertEqual(counts, {"map.pcd": 1, "map.pct-source.pcd": 1})
            session.write_pair_manifest(path, settings)
            pair = json.loads((path / "map.map-pair.json").read_text())
            self.assertEqual(pair["pct_source_pcd"]["sha256"], hashlib.sha256(payload).hexdigest())
            self.assertEqual(pair["localization_pcd"]["max_range_m"], 100)
            self.assertEqual(pair["pct_source_pcd"]["max_range_m"], 15)

    def test_preview(self):
        """Read reordered padded fields, skip invalid points and rotate only the display."""
        fields = [SimpleNamespace(name=k, datatype=7, offset=i * 4, count=1) for i, k in enumerate("zyx")]
        data = np.array([[3, 2, 1, 0], [np.nan, 4, 5, 0]], dtype=">f4").tobytes()
        message = SimpleNamespace(height=1, width=2, point_step=16, fields=fields, is_bigendian=True, data=data)
        axes = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        points = np.frombuffer(session.preview_points(message, axes), dtype="<f4")
        position, yaw = session.preview_pose([1, 2, 3], [0, 0, 0, 1], axes)
        np.testing.assert_equal(points, [-2, 1, 3])
        np.testing.assert_equal(position, points)
        self.assertAlmostEqual(yaw, 0.0)
        message.width, message.data = 200002, data * 100001
        self.assertLessEqual(len(session.preview_points(message, axes)), 100000 * 12)

    def test_truncated_pcd(self):
        """Treat a truncated binary payload as a failed save even after service success."""
        with TemporaryDirectory() as root:
            directory = Path(root)
            (directory / "odometry.tum").write_text("1 0 0 0 0 0 0 1\n")
            header = b"SIZE 4 4 4\nCOUNT 1 1 1\nPOINTS 1\nDATA binary\n"
            for payload in (b"", bytes(11)):
                (directory / "map.pcd").write_bytes(header + payload)
                with self.assertRaises(RuntimeError):
                    session.check_export(directory, session.FAST)
            (directory / "map.pcd").write_bytes(header + bytes(12))
            session.check_export(directory, session.FAST)


class RegisteredMapTest(unittest.TestCase):
    """Verify the external FAST-LIO writer without a ROS installation."""

    def setUp(self):
        """Use a nonidentity phone rotation to detect accidental PCD transforms."""
        root = TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.directory = Path(root.name)
        self.map = RegisteredMap(self.directory, np.diag([-1, -1, 1]))

    def test_sampling_and_export(self):
        """Anchor buckets to the first valid stamp and retain native PCL coordinates."""
        start = 1_797_579_586_975_000_001
        with self.assertRaises(RuntimeError):
            self.map.save()
        with self.assertRaises(ValueError):
            self.map.capture(scan(start - 1, [np.nan]))
        self.map.capture(scan(start, [1, np.nan]))
        for offset in (0, -1, 999_999_999):
            self.assertIsNone(self.map.capture(scan(start + offset, [100])))
        self.map.capture(scan(start + 1_000_000_000, [4]))
        data = self.map.capture(scan(start + 4_000_000_000, [5, 6]))
        np.testing.assert_array_equal(np.frombuffer(data, "<f4").reshape(-1, 3)[:, 0], [-1, -4, -5, -6])
        self.assertEqual(self.map.frames, 3)
        self.assertFalse((self.directory / "map.pcd").exists())
        self.map.save()
        self.map.save()
        self.assertFalse(self.map.partial.exists())
        header, payload = (self.directory / "map.pcd").read_bytes().split(b"DATA binary\n")
        self.assertIn(b"POINTS 4", header)
        points = np.frombuffer(payload, "<f4").reshape(-1, 8)
        np.testing.assert_array_equal(points[:, 0], [1, 4, 5, 6])
        np.testing.assert_array_equal(points[0], [1, 2, 3, 9, 0, 0, 0, 10])
        self.assertEqual(self.map.index.read_text().splitlines(), [
            "1797579586.975000001 1", "1797579587.975000001 1", "1797579590.975000001 2",
        ])

    def test_bounded_preview(self):
        """Decimate the entire sequence without dropping points from the export."""
        self.map.capture(scan(0, np.arange(87_531)))
        data = self.map.capture(scan(1_000_000_000, np.arange(87_531, 230_000)))
        preview = np.frombuffer(data, "<f4").reshape(-1, 3)
        self.assertLessEqual(len(preview), 100_000)
        np.testing.assert_array_equal(preview[:, 0], -np.arange(0, 230_000, 4))
        self.map.save()
        self.assertEqual(self.map.count, 230_000)
        (self.directory / "odometry.tum").write_text("0 0 0 0 0 0 0 1\n")
        session.check_export(self.directory, session.FAST)

    def test_reject_invalid_frames(self):
        """Never mix body-frame, incomplete or malformed records into the PCD."""
        msg = scan(0, [1])
        msg.header.frame_id = "body"
        with self.assertRaises(ValueError):
            self.map.capture(msg)
        msg = scan(0, [1])
        msg.data = msg.data[:-1]
        with self.assertRaises(ValueError):
            self.map.capture(msg)
        msg = scan(0, [1])
        msg.fields.pop()
        with self.assertRaises(ValueError):
            self.map.capture(msg)
        self.assertFalse(self.map.partial.exists())

    def test_retry_incomplete_write(self):
        """Replay a pending scan without appending duplicate payloads or index rows."""
        self.map.capture(scan(0, [1]))
        with patch.object(Path, "open", side_effect=OSError("Disk full")), self.assertRaises(OSError):
            self.map.capture(scan(1_000_000_000, [2]))
        with self.map.partial.open("ab") as stream:
            stream.write(bytes(17))
        with patch.object(Path, "replace", side_effect=OSError("Busy")), self.assertRaises(OSError):
            self.map.save()
        self.assertFalse((self.directory / "map.pcd").exists())
        self.map.save()
        self.assertEqual(self.map.frames, 2)
        self.assertEqual(len(self.map.index.read_text().splitlines()), 2)
        payload = (self.directory / "map.pcd").read_bytes().split(b"DATA binary\n")[1]
        np.testing.assert_array_equal(np.frombuffer(payload, "<f4").reshape(-1, 8)[:, 0], [1, 2])


@unittest.skipUnless(find_spec("rclpy"), "Requires ROS 2 dashboard messages")
class MappingLifecycleTest(unittest.TestCase):
    """Run the dashboard state machine with isolated processes and save services."""

    def setUp(self):
        """Start a real comparison controller with simulated ROS processes."""
        variant = patch.dict(os.environ, D1_FAST_LIO_VARIANT="hku")
        variant.start()
        self.addCleanup(variant.stop)
        with patch.object(sys, "path", [str(SCRIPTS), *sys.path]), patch.dict(sys.modules, mapping_session=session):
            import robot_web
        root = TemporaryDirectory()
        self.addCleanup(root.cleanup)
        with patch.dict(os.environ, SHARED_ROOT=root.name, D1_SLAM_WS=root.name, D1_SLAM_DATA=root.name):
            node = Mock()
            node.count_publishers.return_value = 0
            self.mapping = robot_web.Mapping(node)
        self.mapping.fast_available = True
        with patch.object(robot_web.subprocess, "Popen") as launch:
            launch.return_value.poll.return_value = None
            self.mapping.start("front", "compare")
            self.assertEqual(launch.call_count, 2)
        self.addCleanup(self.mapping.close)
        self.kiss, self.fast = self.mapping.runs.values()
        self.kiss.samples = 2
        (self.kiss.directory / "odometry.tum").write_text("1 0 0 0 0 0 0 1\n")
        self.fast.trajectory.write("1 0 0 0 0 0 0 1\n")
        for run in self.mapping.runs.values():
            run.export = Mock()
            run.stop = Mock()

    def test_tron2_save(self):
        """Trigger native export and reject a single-map response before retrying."""
        with patch.dict(os.environ, D1_FAST_LIO_VARIANT="tron2"):
            candidate = type(self.fast)(session.FAST, self.fast.directory.parent / "native", "front")
        directory = candidate.directory
        (directory / "odometry.tum").write_text("1 0 0 0 0 0 0 1\n")
        payload = b"SIZE 4 4 4\nCOUNT 1 1 1\nPOINTS 1\nDATA binary\n" + bytes(12)
        (directory / "map.pcd").write_bytes(payload)
        with patch("subprocess.run", return_value=Mock(returncode=0, stdout="success=True", stderr="")) as call:
            with self.assertRaises(FileNotFoundError):
                candidate.export()
            self.assertFalse((directory / "map.map-pair.json").exists())
            (directory / "map.pct-source.pcd").write_bytes(payload)
            candidate.export()
            self.assertIn("/fast_lio/save_map", call.call_args.args[0])
        self.assertEqual(candidate.status()["saved_maps"]["map.pcd"], 1)
        self.assertTrue((directory / "map.map-pair.json").exists())

    def test_fast_snapshot(self):
        """Save FAST-LIO locally and reject late scans and poses during export."""
        del self.fast.export
        topics = [call.args[1] for call in self.mapping.node.create_subscription.call_args_list]
        self.assertIn("/fast_lio/cloud_registered", topics)
        self.assertNotIn("/fast_lio/map", topics)
        self.fast.samples = 1
        self.kiss.phase = "running"
        self.mapping.preview(session.FAST, scan(0, [1]))
        self.assertEqual(self.fast.phase, "running")
        self.mapping.preview(session.FAST, scan(500_000_000, [10]))
        self.mapping.preview(session.FAST, scan(1_000_000_000, [2, 3]))
        self.assertEqual(self.fast.version, 2)
        self.assertEqual(len(self.mapping.cloud(session.FAST)), 3 * 12)

        def late_callbacks():
            """Deliver messages after freezing but before stopping the process."""
            self.mapping.preview(session.FAST, scan(2_000_000_000, [4]))
            self.mapping.odometry(session.FAST, None)

        self.fast.stop.side_effect = late_callbacks
        with patch("subprocess.run") as service:
            self.mapping.finish()
            self.mapping.worker.join()
            service.assert_not_called()
        state = self.mapping.status()["outputs"][session.FAST]
        self.assertEqual(state["phase"], "saved")
        self.assertEqual((state["map_scans"], state["map_points"], state["saved_samples"]), (2, 3, 1))
        session.check_export(self.fast.directory, session.FAST)

    def test_failed_capture_retry(self):
        """Freeze the pending frame and allow retrying a disk error from the phone."""
        del self.fast.export
        self.kiss.phase = "running"
        self.fast.samples = 1
        self.mapping.preview(session.FAST, scan(0, [1]))
        with patch.object(Path, "open", side_effect=OSError("Disk full")):
            self.mapping.preview(session.FAST, scan(1_000_000_000, [2]))
        self.assertEqual(self.mapping.status()["phase"], "save_error")
        self.mapping.preview(session.FAST, scan(2_000_000_000, [3]))
        self.mapping.finish()
        self.mapping.worker.join()
        self.assertEqual(self.mapping.status()["phase"], "saved")
        self.assertEqual(self.fast.registered.frames, 2)
        self.assertEqual(self.fast.registered.index.read_text().splitlines()[-1], "1.000000000 1")

    def test_cancel_before_first_pose(self):
        """Discard only unfinished scans when the operator cancels initialization."""
        self.mapping.preview(session.FAST, scan(0, [1]))
        self.assertTrue(self.fast.registered.partial.is_file())
        self.mapping.finish(cancel=True)
        self.mapping.worker.join()
        self.assertFalse(self.fast.registered.partial.exists())
        self.assertFalse(self.fast.registered.index.exists())
        self.assertFalse((self.fast.directory / "map.pcd").exists())

    def test_retry_one_save(self):
        """Never stop a failed estimator or export a successfully saved map twice."""
        self.assertEqual(self.mapping.recording_context()["algorithm"], "compare")
        self.kiss.phase = self.fast.phase = "running"
        self.fast.export.side_effect = [RuntimeError("Test save failure"), None]
        self.mapping.finish()
        self.mapping.worker.join()
        self.assertEqual(self.mapping.status()["phase"], "save_error")
        self.fast.stop.assert_not_called()
        self.mapping.finish()
        self.mapping.worker.join()
        self.assertEqual(self.mapping.status()["phase"], "saved")
        self.assertEqual(self.mapping.status()["outputs"]["kiss_slam"]["saved_samples"], 1)
        self.kiss.export.assert_called_once()
        self.assertEqual(self.fast.export.call_count, 2)
        self.assertIsNone(self.mapping.recording_context())

    def test_only_one_ready(self):
        """Keep a usable map when the other estimator has no IMU initialization."""
        self.kiss.phase = "running"
        with self.assertRaises(ValueError):
            self.mapping.finish(cancel=True)
        self.mapping.finish()
        self.mapping.worker.join()
        self.assertEqual(self.mapping.status()["phase"], "partial")
        self.kiss.export.assert_called_once()
        self.fast.export.assert_not_called()
        self.fast.stop.assert_called_once()
        self.assertIsNone(self.mapping.guard)

    def test_cancel(self):
        """Release both processes and the session lock without exporting empty maps."""
        self.mapping.finish(cancel=True)
        self.mapping.worker.join()
        self.assertEqual(self.mapping.status()["phase"], "idle")
        self.assertIsNone(self.mapping.guard)
        for run in self.mapping.runs.values():
            run.export.assert_not_called()
            run.stop.assert_called_once()

    def test_unavailable(self):
        """Keep the default KISS mode usable on a board without FAST-LIO."""
        self.mapping.finish(cancel=True)
        self.mapping.worker.join()
        self.mapping.fast_available = False
        with self.assertRaisesRegex(ValueError, "not installed"):
            self.mapping.start("front", "compare")
        with patch("subprocess.Popen") as launch:
            launch.return_value.poll.return_value = None
            self.mapping.start("dual")
            self.assertEqual(list(self.mapping.runs), ["kiss_slam"])
            self.assertEqual(self.mapping.lidar, "dual")
            self.mapping.finish(cancel=True)
            self.mapping.worker.join()

    def test_failed_process(self):
        """Distinguish an early exit from a successful two-map export."""
        self.kiss.phase = "running"
        self.fast.proc = Mock()
        self.fast.proc.poll.return_value = 1
        self.assertEqual(self.mapping.status()["outputs"]["fast_lio"]["phase"], "error")
        self.mapping.finish()
        self.mapping.worker.join()
        self.assertEqual(self.mapping.status()["phase"], "partial")
        self.kiss.export.assert_called_once()
        self.fast.export.assert_not_called()
