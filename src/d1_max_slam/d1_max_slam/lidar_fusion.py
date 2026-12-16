#!/usr/bin/env python3
"""Publish one base-frame cloud for each time-matched D1 Max Airy scan pair."""

from functools import partial

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

from d1_max_slam.point_cloud import fuse_pair, point_cloud
from d1_max_slam.scan_pairs import DEFAULT_PAIR_TOLERANCE_MS, ScanPairs


class LidarFusion(Node):
    """Use only the two sensor extrinsics to merge time-matched clouds."""

    def __init__(self):
        """Subscribe to both scanners and their rigid mounting transforms."""
        super().__init__("d1_max_lidar_fusion")
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        tolerance = self.declare_parameter("pair_tolerance_ms", DEFAULT_PAIR_TOLERANCE_MS).value
        self.pairs = ScanPairs(tolerance_ms=tolerance)
        self.unpaired_count = 0
        self.publisher = self.create_publisher(PointCloud2, "points", 2)
        for side in ("front", "rear"):
            self.create_subscription(PointCloud2, side, partial(self.on_scan, side), qos_profile_sensor_data)

    def on_scan(self, side, message):
        """Publish a complete pair stamped with the original front scan time."""
        pair = self.pairs.add(side, message)
        if pair is None:
            self.unpaired_count += 1
            if self.unpaired_count >= 10:
                self.get_logger().warning(
                    f"Waiting for front and rear scans within {self.pairs.tolerance_ns / 1e6:g} ms.",
                    throttle_duration_sec=5.0,
                )
            return
        self.unpaired_count = 0
        try:
            transforms = {
                msg.header.frame_id: self.buffer.lookup_transform(
                    self.base_frame, msg.header.frame_id, Time(),
                ).transform for msg in pair
            }
        except TransformException:
            self.get_logger().warning("Waiting for both LiDAR extrinsics.", throttle_duration_sec=5.0)
            return
        points = fuse_pair(pair, transforms)
        if len(points):
            self.publisher.publish(point_cloud(points, self.base_frame, pair[0].header.stamp))


def main():
    """Run the fusion node until the experiment exits."""
    rclpy.init()
    node = LidarFusion()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
