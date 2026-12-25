"""Opt-in ROS integration test for the installed, unmodified SCAN planner."""

import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[1]
HEIGHT = 0.54424959


TRON2 = os.environ.get("D1_RUN_SCAN_TESTS") == "tron2"


@unittest.skipUnless(TRON2 or os.environ.get("D1_RUN_SCAN_TESTS") == "1", "Requires a private ROS domain and built SCAN")
class ScanIntegrationTest(unittest.TestCase):
    """Drive the public topics with synthetic observations and inspect actual planner replies."""

    def setUp(self):
        """Create an isolated clock, an elevated route and a sloping floor with a side wall."""
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry, Path as RosPath
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import String
        from tf2_ros import TransformBroadcaster
        from trajectory_msgs.msg import MultiDOFJointTrajectory

        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        node = self.node = rclpy.create_node("scan_test")
        self.addCleanup(node.destroy_node)
        self.clock = node.create_publisher(Clock, "/clock", 10)
        self.tf = TransformBroadcaster(node)
        self.pose = node.create_publisher(PoseStamped, "/localization/pose", 2)
        self.odom = node.create_publisher(Odometry, "/localization/odometry", 2)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = node.create_publisher(String, "/localization/status", retained)
        self.paths = node.create_publisher(RosPath, "/global_planning/path", retained)
        self.global_status = node.create_publisher(String, "/global_planning/status", retained)
        self.states, self.results, self.previews = [], [], []
        self.observed = False
        node.create_subscription(String, "/local_planning/status", self.states.append, retained)
        node.create_subscription(MultiDOFJointTrajectory, "/local_planning/trajectory", self.results.append, retained)
        node.create_subscription(RosPath, "/local_planning/path", self.previews.append, retained)
        node.create_subscription(PointCloud2, "/local_planning/obstacles", self._grid, qos_profile_sensor_data)
        self.ns = 1_000_000_000
        self.send_cloud = self.send_tf = True
        floor = [(x, y, x * 0.08) for x in np.arange(0.65, 3.5, 0.16) for y in np.arange(-0.25, 0.25, 0.10)]
        wall = [(x, 1.5, z) for x in np.arange(0.65, 3.5, 0.16) for z in np.arange(0.25, 0.75, 0.12)]
        self.xyz = np.array(floor + wall, dtype=np.float32)

    def _grid(self, msg):
        """Verify actual occupancy integration in the requested planning frame."""
        if msg.width and msg.header.frame_id == "map":
            self.observed = True

    def _stop(self):
        """Shut down the launch service and its child nodes, even on assertion failure."""
        if self.launch.poll() is None:
            self.launch.send_signal(signal.SIGINT)
            self.launch.wait(timeout=15)

    def _start(self, source):
        """Launch through the installed experiment entry point after publishing retained inputs."""
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import String

        self.source = source
        topic = "/localization/cloud" if source == "registered" else "/front_lidar"
        self.cloud = self.node.create_publisher(PointCloud2, topic, 2)
        self.status.publish(String(data="tracking"))
        self._route(3.0)
        profile_path = ROOT / "config/experiments" / ("scan_planner_tron2.yaml" if TRON2 else "scan_planner.yaml")
        profile = yaml.safe_load(profile_path.read_text(encoding="utf-8"))
        profile["cloud_source"] = source
        profile["lidar_extrinsics"] = str((profile_path.parent / profile["lidar_extrinsics"]).resolve())
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        config = Path(folder.name) / "local.yaml"
        config.write_text(yaml.safe_dump(profile), encoding="utf-8")
        self.launch = subprocess.Popen(["ros2", "launch", "d1_max_slam", "experiment.launch.py",
                                        f"experiment_config:={config}"])
        self.addCleanup(self._stop)

    def _route(self, distance, start=0.0):
        """Replace a retained reference path or withdraw it when distance is zero."""
        from rclpy.time import Time
        from std_msgs.msg import String
        from d1_max_slam.global_planning_ros import path_message

        route = [(x, 0.0, HEIGHT + 0.08 * x, 0.0, 0.0, 0.0, 1.0) for x in np.linspace(start, distance, 7)]
        stamp = Time(nanoseconds=self.ns).to_msg()
        self.paths.publish(path_message(route if distance else (), "map", stamp))
        self.global_status.publish(String(data="succeeded" if distance else "planning"))

    def _step(self):
        """Publish 10 Hz measurements without using the local result to move the robot."""
        import rclpy
        from geometry_msgs.msg import PoseStamped, TransformStamped
        from nav_msgs.msg import Odometry
        from rclpy.time import Time
        from rosgraph_msgs.msg import Clock
        from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
        from std_msgs.msg import Header

        self.ns += 100_000_000
        stamp = Time(nanoseconds=self.ns).to_msg()
        self.clock.publish(Clock(clock=stamp))
        header = Header(frame_id="map", stamp=stamp)
        pose = PoseStamped(header=header)
        pose.pose.position.z = HEIGHT
        pose.pose.orientation.w = 1.0
        self.pose.publish(pose)
        odom = Odometry(header=Header(frame_id="odom", stamp=stamp), child_frame_id="base_link")
        odom.pose.pose.position.x = 100.0
        self.odom.publish(odom)
        if self.send_cloud:
            xyz = self.xyz
            if self.source == "front":
                xyz = np.column_stack((HEIGHT - 0.0377 - xyz[:, 2], xyz[:, 1], xyz[:, 0] - 0.4043))
            frame = "map" if self.source == "registered" else "rslidar_head"
            self.cloud.publish(create_cloud_xyz32(Header(frame_id=frame, stamp=stamp), xyz))
        if self.send_tf:
            tf = TransformStamped(header=header, child_frame_id="base_link")
            tf.transform.translation.z = HEIGHT
            tf.transform.rotation.w = 1.0
            self.tf.sendTransform(tf)
        deadline = time.monotonic() + 0.10
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def _wait(self, state, timeout=10):
        """Wait for the public state and both outputs to agree across separate DDS topics."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.assertIsNone(self.launch.poll(), "Planner launch exited prematurely.")
            self._step()
            if (self.states and self.states[-1].data == state and self.results and self.previews
                    and bool(self.results[-1].points) == bool(self.previews[-1].poses) == (state == "active")):
                return
        self.fail(f"Expected {state}, observed {[s.data for s in self.states]}")

    def _verify_curve(self, distance):
        """Compare start, end, frame and native timing to the requested 3D route."""
        self._wait("active")
        result = self.results[-1]
        preview = self.previews[-1]
        self.assertEqual(result.header.frame_id, "map")
        self.assertEqual(result.header, preview.header)
        self.assertEqual(result.joint_names, ["base_link"])
        self.assertEqual(len(result.points), len(preview.poses))
        self.assertGreater(len(result.points), 5)
        times = [p.time_from_start.sec * 1e9 + p.time_from_start.nanosec for p in result.points]
        self.assertEqual(times[0], 0)
        self.assertTrue(np.all(np.diff(times) > 0))
        self.assertLessEqual(max(np.diff(times)), 50_000_001)
        start, end = (result.points[i].transforms[0].translation for i in (0, -1))
        self.assertAlmostEqual(start.z, HEIGHT, delta=0.05)
        self.assertAlmostEqual(end.x, distance, delta=0.1)
        self.assertAlmostEqual(end.z, HEIGHT + 0.08 * distance, delta=0.06)
        self.assertAlmostEqual(end.z, preview.poses[-1].pose.position.z)
        self.assertTrue(self.observed, "No nonempty SCAN occupancy grid received.")

    def test_registered(self):
        """Verify preemption, withdrawal, recovery, and tracking loss on registered clouds."""
        from std_msgs.msg import String

        self._start("registered")
        self._verify_curve(3.0)
        self._route(0)
        self._wait("waiting_for_path")
        self._route(2.0)
        self._verify_curve(2.0)
        self.status.publish(String(data="lost"))
        self._wait("waiting_for_localization")
        self.status.publish(String(data="tracking"))
        self._wait("waiting_for_path")

    @unittest.skipUnless(TRON2, "The start-distance gate is specific to TRON2.")
    def test_start_rejection(self):
        """Verify native rejection withdraws an active result and permits a new route."""
        self._start("registered")
        self._verify_curve(3.0)
        self._route(3.0, start=0.8)
        self._wait("failed")
        self._route(2.0)
        self._verify_curve(2.0)

    def test_front(self):
        """Require a timestamped sensor origin and expire a trajectory on point loss."""
        self.send_tf = False
        self._start("front")
        self._wait("waiting_for_cloud")
        self.send_tf = True
        self._verify_curve(3.0)
        self.send_cloud = False
        self._wait("waiting_for_cloud")

    def test_obstacle(self):
        """Require a lateral detour around a vertical strip across the straight reference."""
        post = [(1.5, y, z) for y in np.arange(-0.1, 0.11, 0.04) for z in np.arange(0.15, 1.1, 0.04)]
        self.xyz = np.vstack([self.xyz, np.asarray(post, dtype=np.float32)])
        self._start("registered")
        self._verify_curve(3.0)
        xy = np.array([(p.pose.position.x, p.pose.position.y) for p in self.previews[-1].poses])
        distance = np.hypot(xy[:, 0] - 1.5, np.maximum(abs(xy[:, 1]) - 0.1, 0))
        self.assertGreater(float(distance.min()), 0.35)
