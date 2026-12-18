"""Verify the simulated camera's ROS endpoints and wall-clock rate reporting."""

from pathlib import Path
from types import SimpleNamespace

import rclpy
from rclpy.qos import HistoryPolicy, ReliabilityPolicy

from visual_grasping.perception.rgbd import Camera
from visual_grasping.sensors import camera_node


def test_reliable_triplets():
    """Check all raw subscriptions, processed publications and consumer subscriptions."""
    config = Path(__file__).resolve().parents[1] / "config/gemini305.yaml"
    rclpy.init(args=["--ros-args", "-p", f"config:={config}"])
    try:
        node = camera_node.WristCamera()
        try:
            Camera(node)
            topics = {"color", "depth", "camera_info"}
            raw = {f"/wrist_camera/raw/{topic}" for topic in topics}
            processed = {f"/wrist_camera/{topic}" for topic in topics}
            for endpoints, expected in ((node.subscriptions, raw | processed), (node.publishers, processed)):
                streams = [item for item in endpoints if item.topic_name.startswith("/wrist_camera/")]
                assert {item.topic_name for item in streams} == expected
                for stream in streams:
                    assert stream.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                    assert stream.qos_profile.history == HistoryPolicy.KEEP_LAST
                    assert stream.qos_profile.depth == 5
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


def test_wall_rate_counts_intervals(monkeypatch):
    """Count intervals rather than frames, carrying the boundary frame across reports."""
    timestamps = iter([1.0, 3.0, 6.0, 11.0])
    monkeypatch.setattr(camera_node, "time", SimpleNamespace(monotonic=timestamps.__next__))
    messages = []
    node = SimpleNamespace(rate_start=None, published=0, get_logger=lambda: SimpleNamespace(info=messages.append))
    for _ in range(4):
        camera_node.WristCamera._record_publication(node)
    assert len(messages) == 2
    assert "0.40 Hz" in messages[0]
    assert "0.20 Hz" in messages[1]
