"""Check the D1 Max robot profile against the model and the AIRY scan convention."""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree
from zipfile import ZipFile

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from d1_max_slam.lidar_extrinsics import LIDAR_FRAMES, load_extrinsics


ROOT = Path(__file__).resolve().parents[3]
PROFILE = ROOT / "src/d1_max_slam/config/experiments/kiss_slam_robot.yaml"
ARCHIVE = ROOT / "assert/fire_robot.zip"


class LidarExtrinsicsTest(unittest.TestCase):
    """Prevent sensor-to-body inversions and unintentional changes to the robot axes."""

    def setUp(self):
        """Load the same profile-relative transform file as the robot launcher."""
        self.profile = yaml.safe_load(PROFILE.read_text(encoding="utf-8"))
        self.path = PROFILE.parent / self.profile["lidar_extrinsics"]
        self.transforms = load_extrinsics(self.path, self.profile["base_frame"])

    def test_sensor_directions(self):
        """Project a positive-Z return and a lateral offset for both opposing scanners."""
        self.assertEqual(self.profile["lidar"], "dual")
        self.assertEqual(self.profile["base_frame"], "base_link")
        point = np.array([.2, .3, 2., 1.])
        front = self.transforms["rslidar_head"]
        rear = self.transforms["rslidar_tail"]
        np.testing.assert_allclose(front @ point, [2.4043, .3, -.2377, 1])
        np.testing.assert_allclose(rear @ point, [-2.4043, -.3, -.2377, 1])
        np.testing.assert_allclose((np.linalg.inv(front) @ rear)[:3, 3], [0, 0, -.8086])

    @unittest.skipUnless(ARCHIVE.is_file(), "The vendor's 29-link URDF archive is optional")
    def test_urdf_and_scan_axes(self):
        """Compose the fixed URDF mounts with the scan axes used in simulation."""
        config = ROOT / "sim/robots/d1_max/d1_max_lidar.yaml"
        sensors = yaml.safe_load(config.read_text(encoding="utf-8"))["lidars"]
        with ZipFile(ARCHIVE) as archive:
            models = [ElementTree.fromstring(archive.read(file)) for file in archive.namelist()
                      if file.lower().endswith(".urdf")]
        model, = [m for m in models if len(m.findall("link")) == 29]
        for frame in LIDAR_FRAMES.values():
            sensor = sensors[frame]
            joint, = [j for j in model.findall("joint") if j.find("child").get("link") == sensor["link"]]
            self.assertEqual(joint.get("type"), "fixed")
            self.assertEqual(joint.find("parent").get("link"), "BASE_LINK")
            origin = joint.find("origin")
            mount, axes = np.eye(4), np.eye(4)
            mount[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
            mount[:3, :3] = Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" ")).as_matrix()
            axes[:3, 3] = sensor["xyz_m"]
            axes[:3, :3] = Rotation.from_euler("xyz", sensor["rpy_rad"]).as_matrix()
            np.testing.assert_allclose(mount @ axes, self.transforms[frame], atol=1e-12)

    def test_invalid_extrinsics(self):
        """Reject a different parent, an incomplete pair or an improper rotation."""
        with self.assertRaises(ValueError):
            load_extrinsics(self.path, "rslidar_head")
        with TemporaryDirectory() as folder:
            path = Path(folder) / "mounts.yaml"
            config = yaml.safe_load(self.path.read_text(encoding="utf-8"))
            config["transforms"]["rslidar_head"][0][2] = -1
            path.write_text(yaml.safe_dump(config), encoding="utf-8")
            with self.assertRaises(ValueError):
                load_extrinsics(path)
            del config["transforms"]["rslidar_head"]
            path.write_text(yaml.safe_dump(config), encoding="utf-8")
            with self.assertRaises(ValueError):
                load_extrinsics(path)
