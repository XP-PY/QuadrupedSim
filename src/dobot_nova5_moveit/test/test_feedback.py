"""Test the Nova 5 feedback decoder using synthetic V4 records only."""

import math
from importlib.util import find_spec
import struct
import unittest
from unittest.mock import Mock, patch

import numpy as np

from dobot_nova5_moveit.teleoperation import feedback
from dobot_nova5_moveit.teleoperation.sdk import official_sdk


def record(stamp=1000):
    """Build a V4 packet with distinct commanded and measured joint values."""
    packet = bytearray(1440)
    struct.pack_into("<H", packet, 0, 1440)
    struct.pack_into("<2Q", packet, 24, 4, stamp)
    struct.pack_into("<Q", packet, 48, 0x0123456789ABCDEF)
    struct.pack_into("<6d", packet, 192, *([99.] * 6))
    struct.pack_into("<6d", packet, 432, 356.4, -108., 140., -42., -30., 0.)
    struct.pack_into("<6d", packet, 480, 1., 2., 3., 4., 5., 6.)
    struct.pack_into("<6d", packet, 624, 165., -222., 521., -90., 0., 90.)
    struct.pack_into("<4d", packet, 1384, 0.5, -0.5, -0.5, 0.5)
    return packet


class FeedbackTest(unittest.TestCase):
    """Protect the receive-only contract, frame layout and time handling."""

    def test_actual_measurements(self):
        """Keep the original multi-turn angle and convert SDK degrees to ROS radians."""
        frame = feedback.decode(record(), 12345)
        self.assertEqual((frame.received_ns, frame.device_ms, frame.mode), (12345, 1000, 4))
        for actual, expected in zip(frame.position, (356.4, -108., 140., -42., -30., 0.), strict=True):
            self.assertAlmostEqual(math.degrees(actual), expected)
        self.assertEqual(frame.velocity, tuple(map(math.radians, range(1, 7))))
        np.testing.assert_allclose(frame.tcp, (0.165, -0.222, 0.521, -0.5, -0.5, 0.5, 0.5), atol=1e-15)
        self.assertEqual(frame.rpy_deg, (-90., 0., 90.))

    def test_invalid_tool_vector(self):
        """Withhold the entire pose on a non-finite measured position or angle."""
        for i in range(6):
            data = record()
            struct.pack_into("<d", data, 624 + 8*i, math.nan if i % 2 else math.inf)
            frame = feedback.decode(data, 0)
            self.assertIsNone(frame.tcp)
            self.assertIsNone(frame.rpy_deg)
            self.assertIn("ToolVectorActual", frame.frame_issue)

    def test_sdk_record(self):
        """Read only the measured tool vector even when quaternion fields are unusable."""
        packet = record()
        fields = np.frombuffer(packet, dtype=official_sdk().MyType)[0]
        fields["TargetQuaternion"] = [1., 0., 0., 0.]
        fields["ToolVectorActual"][:3] = [5., 6., 7.]
        for value in ([1., 0., 0., 0.], 0., math.nan):
            fields["ActualQuaternion"] = value
            frame = feedback.decode(packet, 0)
            self.assertEqual(frame.frame_issue, "")
            np.testing.assert_allclose(frame.tcp, (.005, .006, .007, -.5, -.5, .5, .5), atol=1e-15)

    @unittest.skipUnless(find_spec("mujoco"), "Requires the teleoperation MuJoCo environment.")
    def test_servop_orientation_source(self):
        """Reproduce a 0.017286 degree discrepancy without changing the measured wire pose."""
        from dobot_nova5_moveit.teleoperation.cartesian import servo_pose

        packet = record()
        fields = np.frombuffer(packet, dtype=official_sdk().MyType)[0]
        fields["ToolVectorActual"][3:] = [-90., 0., 90.017286]
        frame = feedback.decode(packet, 0)
        pose = servo_pose(frame, (0.,) * 6, None, .5)
        self.assertEqual(pose, (165., -222., 521., -90., 0., 90.017286))

    def test_bare_flange_only(self):
        """Suppress the flange comparison for nonzero user or tool IDs and offsets."""
        for offset in (1012, 1013, 1200, 1248):
            data = record()
            if offset < 1200:
                data[offset] = 1
            else:
                struct.pack_into("<d", data, offset, 12.)
            self.assertIsNone(feedback.decode(data, 0).tcp)
            self.assertIsNone(feedback.decode(data, 0).rpy_deg)

    def test_drive_flags(self):
        """Distinguish enable, error, collision and paused flags in the V4 layout."""
        fields = {1026: "enabled", 1029: "error", 1038: "collision", 1015: "paused"}
        for offset, flag in fields.items():
            data = record()
            data[offset] = 1
            frame = feedback.decode(data, 0)
            self.assertEqual([key for key in fields.values() if getattr(frame, key)], [flag])

    def test_stop_signals(self):
        """Decode active-low V4 stop bits independently of the alarm latch and sign bit."""
        for raw in range(256):
            data = record()
            data[1029] = 1
            data[1420] = raw
            frame = feedback.decode(data, 1)
            self.assertTrue(frame.error)
            self.assertEqual(frame.safety_stops_released, all(raw & (1 << i) for i in (0, 1, 5, 6)), raw)

    def test_inactive_flags(self):
        """Require all controller activity flags to be clear for alarm recovery."""
        self.assertTrue(feedback.decode(record(), 1).inactive)
        for key in ("RunQueuedCmd", "RunningStatus", "DragStatus", "JogStatusCR",
                    "EnableStatus", "ErrorStatus"):
            data = record()
            values = np.frombuffer(data, dtype=official_sdk().MyType)
            values[key] = 2 if key in ("EnableStatus", "ErrorStatus") else 1
            self.assertFalse(feedback.decode(data, 1).inactive, key)

    def test_payload(self):
        """Detect nonzero payload and center offsets even with Tool 0 active."""
        self.assertTrue(feedback.decode(record(), 0).unloaded)
        payload = (1.712, 0., 2.6, 115.9)
        packet = record()
        struct.pack_into("<4d", packet, 1168, *payload)
        self.assertEqual(feedback.decode(packet, 0).payload, payload)
        for offset in range(1168, 1200, 8):
            data = record()
            struct.pack_into("<d", data, offset, 0.5)
            self.assertFalse(feedback.decode(data, 0).unloaded)

    def test_malformed_records(self):
        """Reject short, misaligned, impossible and non-finite records."""
        for packet in (record()[:-1], record(0), bytes(1440)):
            with self.assertRaises(ValueError):
                feedback.decode(packet, 0)
        for offset, value in ((0, 0.), (48, 0.), (432, math.nan), (480, math.inf), (440, 721.)):
            packet = record()
            struct.pack_into("<d", packet, offset, value)
            with self.assertRaises(ValueError):
                feedback.decode(packet, 0)

    def test_tcp_segmentation_and_backlog(self):
        """Buffer partial data and select the most recent complete record in a read."""
        stream = Mock()
        stream.recv.side_effect = [record()[:511], record()[511:] + record(1008) + record(1016)[:15],
                                   record(1016)[15:], record()[:44], b""]
        frames = feedback.samples(stream)
        self.assertEqual(next(frames).device_ms, 1008)
        self.assertEqual(next(frames).device_ms, 1016)
        with self.assertRaises(ConnectionError):
            next(frames)

    def test_clock_regression(self):
        """Skip duplicates and break the connection on a backwards device clock."""
        stream = Mock()
        stream.recv.side_effect = [record(), record(), record(1008), record(990)]
        frames = feedback.samples(stream)
        self.assertEqual(next(frames).device_ms, 1000)
        self.assertEqual(next(frames).device_ms, 1008)
        with self.assertRaises(ConnectionError):
            next(frames)

    def test_repeated_stamp_timeout(self):
        """Make duplicate packets unable to keep a frozen display live."""
        stream = Mock()
        stream.recv.return_value = record()
        with patch.object(feedback.time, "monotonic", side_effect=[0., 0.01, 0.2, 0.3]):
            frames = feedback.samples(stream)
            next(frames)
            with self.assertRaises(TimeoutError):
                next(frames)

    def test_socket_contract(self):
        """Use only the fixed feedback endpoint and receive operations."""
        stream = Mock(spec=["settimeout", "recv"])
        stream.recv.side_effect = [record(), b""]
        with patch.object(feedback.socket, "create_connection") as connect:
            connect.return_value.__enter__.return_value = stream
            frames = feedback.read_feedback("localhost")
            self.assertEqual(next(frames).mode, 4)
            with self.assertRaises(ConnectionError):
                next(frames)
            connect.assert_called_once_with(("localhost", 30004), timeout=2.)
            connect.return_value.__exit__.assert_called_once()
