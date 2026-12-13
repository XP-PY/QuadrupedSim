#!/usr/bin/env python3
"""Publish one base-frame cloud for each simultaneous D1 Max Airy scan pair."""

from functools import partial

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

from d1_max_slam.point_cloud import ScanPairs, fuse_pair, point_cloud


class LidarFusion(Node):
    """Use only the two sensor extrinsics to merge time-matched clouds."""

    def __init__(self):
        """Subscribe to both scanners and their rigid mounting transforms."""
        super().__init__("d1_max_lidar_fusion")
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pairs = ScanPairs()
        self.unpaired_count = 0
        self.publisher = self.create_publisher(PointCloud2, "points", 2)
        for side in ("front", "rear"):
            self.create_subscription(PointCloud2, side, partial(self.on_scan, side), qos_profile_sensor_data)

    def on_scan(self, side, message):
        """Transform one complete pair into the base frame at the common acquisition time."""
        pair = self.pairs.add(side, message)
        if pair is None:
            self.unpaired_count += 1
            if self.unpaired_count >= 10:
                self.get_logger().warning(
                    "Waiting for front and rear scans with identical timestamps.",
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
            self.publisher.publish(point_cloud(points, self.base_frame, message.header.stamp))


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
