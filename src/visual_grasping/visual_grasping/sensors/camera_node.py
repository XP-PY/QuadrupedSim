#!/usr/bin/env python3
"""Publish synchronized Gemini 305 observations on the existing wrist topics."""

from collections import deque
from pathlib import Path
import sys

import message_filters
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
import yaml

from visual_grasping.perception.rgbd import image_array
from visual_grasping.sensors.gemini305 import Gemini305


class WristCamera(Node):
    """Preserve capture stamps while delaying complete RGB-D observations."""

    def __init__(self):
        """Read the selected camera profile and connect to the raw MuJoCo topics."""
        super().__init__("gemini305_camera")
        path = Path(self.declare_parameter("config", "").value)
        config = yaml.safe_load(path.read_text(encoding="utf-8"))
        self.sensor = Gemini305(config["gemini305"])
        length = int(config["publish_rate_hz"] * self.sensor.latency_ns / 1e9) + 5
        self.pending = deque(maxlen=length)
        self.last_stamp = None
        self.streams = []
        self.outputs = []
        for name, kind in (("color", Image), ("depth", Image), ("camera_info", CameraInfo)):
            self.streams.append(message_filters.Subscriber(
                self, kind, f"/wrist_camera/raw/{name}", qos_profile=qos_profile_sensor_data))
            self.outputs.append(self.create_publisher(kind, f"/wrist_camera/{name}", qos_profile_sensor_data))
        # One MuJoCo rendering produces all three messages with identical stamps.
        self.sync = message_filters.TimeSynchronizer(self.streams, 5)
        self.sync.registerCallback(self.receive)
        self.create_timer(0.002, self.flush)
        self.get_logger().info("Gemini 305 aligned RGB-D enabled (16UC1, millimeters).")

    def receive(self, color, depth, info):
        """Process a registered triplet and discard queued frames on a simulation reset."""
        if (len({m.header.frame_id for m in (color, depth, info)}) != 1
                or len({(m.width, m.height) for m in (color, depth, info)}) != 1):
            raise ValueError("MuJoCo RGB, depth and intrinsics must share a resolution and optical frame.")
        if depth.encoding != "32FC1":
            raise ValueError(f"Expected metric 32FC1 MuJoCo depth, got {depth.encoding}.")
        stamp = Time.from_msg(depth.header.stamp).nanoseconds
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.pending.clear()
        self.last_stamp = stamp
        z = image_array(depth, np.float32, 1)[..., 0]
        mm = self.sensor.depth_mm(z, info.k)
        output = Image(header=depth.header, width=depth.width, height=depth.height,
                       encoding="16UC1", is_bigendian=int(sys.byteorder == "big"),
                       step=depth.width * 2, data=mm.tobytes())
        self.pending.append((stamp + self.sensor.latency_ns, (color, output, info)))
        self.flush()

    def flush(self):
        """Publish due triplets together, counting render time toward the latency budget."""
        now = self.get_clock().now().nanoseconds
        while self.pending and self.pending[0][0] <= now:
            _, messages = self.pending.popleft()
            for publisher, message in zip(self.outputs, messages):
                publisher.publish(message)


def main():
    """Run the simulated camera until the ROS launch session ends."""
    rclpy.init()
    node = WristCamera()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
