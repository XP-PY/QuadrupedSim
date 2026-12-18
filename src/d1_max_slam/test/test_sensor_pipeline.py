"""Verify the simulated measurement geometry and ROS point-cloud transport."""

from copy import deepcopy
from importlib.util import find_spec
from types import SimpleNamespace
import unittest

import numpy as np

from d1_max_slam.acquisition import Acquisition, CHANNELS, COLUMNS


@unittest.skipUnless(find_spec("rclpy") and find_spec("mujoco"), "Requires ROS 2 and MuJoCo")
class SensorPipelineTest(unittest.TestCase):
    """Check measurements before any SLAM algorithm is involved."""

    def test_consecutive_imu_samples(self):
        """Refresh both IMUs after each change to the same replay state."""
        import mujoco
        from builtin_interfaces.msg import Time

        from d1_max_slam.simulation import Simulation

        model = mujoco.MjModel.from_xml_string("""
            <mujoco>
              <worldbody>
                <body>
                  <freejoint/>
                  <geom type="sphere" size="0.05"/>
                  <site name="front" pos="0.4 0 0"/>
                  <site name="rear" pos="-0.4 0 0"/>
                </body>
              </worldbody>
              <sensor>
                <gyro name="front_gyro" site="front"/>
                <accelerometer name="front_accelerometer" site="front"/>
                <gyro name="rear_gyro" site="rear"/>
                <accelerometer name="rear_accelerometer" site="rear"/>
              </sensor>
            </mujoco>
        """)
        data = mujoco.MjData(model)
        messages = {name: [] for name in ("front", "rear")}
        sensor = SimpleNamespace(
            _model=model, _data=data, _imu_frames={name: name for name in messages},
            _imu_publishers={name: SimpleNamespace(publish=items.append) for name, items in messages.items()},
        )
        for i, (acc, yaw_rate, yaw_acc) in enumerate(((0, 0, 0), (1, 2, 3), (-2, -1, -4), (0, 0, 0))):
            data.time = i * 0.005
            data.qvel[5] = yaw_rate
            data.qacc[0], data.qacc[5] = acc, yaw_acc
            mujoco.mj_kinematics(model, data)
            Simulation._publish_imu(sensor, Time(nanosec=i * 5_000_000))
            for name, x in (("front", 0.4), ("rear", -0.4)):
                sample = messages[name][i]
                linear = sample.linear_acceleration
                self.assertAlmostEqual(sample.angular_velocity.z, yaw_rate)
                np.testing.assert_allclose(
                    [linear.x, linear.y, linear.z], [acc - x * yaw_rate ** 2, x * yaw_acc, 9.81], atol=1e-9,
                )

    def test_wall_during_motion(self):
        """Trace a wall from a translating and turning frame without compensating hits."""
        import mujoco

        from d1_max_slam.simulation import Simulation

        model = mujoco.MjModel.from_xml_string("""
            <mujoco>
              <worldbody>
                <geom type="box" size="0.1 10 10" pos="5.1 0 0"/>
                <body>
                  <freejoint/>
                  <geom type="sphere" size="0.05" group="1"/>
                  <site name="lidar"/>
                </body>
              </worldbody>
            </mujoco>
        """)
        data = mujoco.MjData(model)
        sensor = SimpleNamespace(_model=model, _base_address=0, _max_range=60.0)
        sensor._trace_rays = Simulation._trace_rays.__get__(sensor)
        rays = np.tile([1.0, 0.0, 0.0], (CHANNELS * COLUMNS, 1))
        for profile, steps in (("timing", 60), ("motion", 60), ("motion", COLUMNS)):
            settings = dict(sweep_duration_s=0.1, sweep_steps=steps)
            acq = Acquisition(settings, 10, ["lidar"], profile)
            data.qpos[:] = [1, 0, 0, 1, 0, 0, 0]
            ranges = []
            for batch in acq.batches(rays, 4):
                # One meter and one radian per second, ending at x=1 and yaw=0.
                poses = {t: [1 + t, 0, 0, np.cos(t / 2), 0, 0, np.sin(t / 2)] for t, _ in batch}
                ranges.append(Simulation._trace_batch(sensor, data, "lidar", batch, poses if acq.distort else None))
            points = acq.measure("lidar", rays, np.concatenate(ranges), (0.1, 60))
            self.assertEqual(len(points), len(rays))
            t = points[:, 3] if acq.distort else np.zeros(len(points))
            tolerance = 0.0012 if steps == 60 and acq.distort else 1e-10
            np.testing.assert_allclose(points[:, 0], (4 - t) / np.cos(t), atol=tolerance, rtol=0)


@unittest.skipUnless(find_spec("rclpy"), "Requires ROS 2")
class PointCloudTest(unittest.TestCase):
    """Verify ROS message conversion without depending on the simulator."""

    def test_ros_fusion_and_legacy_times(self):
        """Preserve signed times across masking, old bag decoding and ROS fusion."""
        from builtin_interfaces.msg import Time

        from d1_max_slam.point_cloud import fuse_pair, point_cloud, scan_in_base

        hits = np.array([[1, 0, 0, -0.1], [0, 0, 0, -0.04], [2, 0, 0, 0]], dtype=np.float32)
        front = point_cloud(hits, "front", Time())
        rear = point_cloud(hits, "rear", Time())
        self.assertEqual(front.fields[-1].name, "time")
        pair = fuse_pair((front, rear), {"front": None, "rear": None})
        np.testing.assert_array_equal(pair, hits[[0, 2, 0, 2]])
        # Avoid mutating the message builder's shared PointField instances.
        legacy = deepcopy(front)
        legacy.fields[-1].name = "time_offset_s"
        np.testing.assert_array_equal(scan_in_base(legacy, None), hits[[0, 2]])
        xyz = point_cloud(hits[:, :3], "front", Time())
        np.testing.assert_array_equal(scan_in_base(xyz, None), hits[[0, 2], :3])

    def test_fused_offsets_use_front_header(self):
        """Preserve acquisition instants and source messages across unequal headers."""
        from builtin_interfaces.msg import Time

        from d1_max_slam.point_cloud import fuse_pair, point_cloud

        hits = np.array([[1, 0, 0, -0.05]], dtype=np.float32)
        front = point_cloud(hits, "front", Time(sec=11))
        rear = point_cloud(hits, "rear", Time(sec=10, nanosec=999_961_853))
        original = bytes(rear.data)
        fused = fuse_pair((front, rear), {"front": None, "rear": None})
        np.testing.assert_allclose(fused[:, 3], [-0.05, -0.050038147], atol=1e-8)
        self.assertEqual(bytes(rear.data), original)
        self.assertEqual(rear.header.stamp.nanosec, 999_961_853)

    def test_fusion_header_in_both_arrival_orders(self):
        """Use the same front stamp even when the rear callback completes the pair."""
        from unittest.mock import Mock

        from builtin_interfaces.msg import Time

        from d1_max_slam.lidar_fusion import LidarFusion
        from d1_max_slam.point_cloud import point_cloud
        from d1_max_slam.scan_pairs import ScanPairs

        xyz = np.array([[1, 0, 0]], dtype=np.float32)
        front = point_cloud(xyz, "front", Time(sec=2, nanosec=40_000))
        rear = point_cloud(xyz, "rear", Time(sec=2))
        for order in ((front, rear), (rear, front)):
            node = SimpleNamespace(pairs=ScanPairs(), base_frame="base_link", unpaired_count=0,
                                   buffer=Mock(), publisher=Mock())
            node.buffer.lookup_transform.return_value.transform = None
            for msg in order:
                LidarFusion.on_scan(node, msg.header.frame_id, msg)
            node.publisher.publish.assert_called_once()
            fused = node.publisher.publish.call_args.args[0]
            self.assertEqual(fused.header.stamp, front.header.stamp)
            self.assertEqual(fused.header.frame_id, "base_link")
            self.assertEqual(fused.width, 2)
