#!/usr/bin/env python3
"""Broadcast the selected D1 Max LiDAR mounts for the lifetime of robot mapping."""

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster

from d1_max_slam.lidar_extrinsics import LIDAR_FRAMES, load_extrinsics, ros_transform


def main():
    """Publish both mounts in one transient sample so late listeners receive all frames."""
    rclpy.init()
    node = rclpy.create_node("d1_max_static_lidar_tf")
    try:
        parent = node.declare_parameter("base_frame", "base_link").value
        path = node.declare_parameter("extrinsics_file", "").value
        frames = node.declare_parameter("frames", list(LIDAR_FRAMES.values())).value
        matrices = load_extrinsics(path, parent)
        header = Header(frame_id=parent, stamp=node.get_clock().now().to_msg())
        broadcaster = StaticTransformBroadcaster(node)
        broadcaster.sendTransform([
            TransformStamped(header=header, child_frame_id=frame,
                             transform=ros_transform(matrices[frame])) for frame in frames
        ])
        node.get_logger().info(f"Publishing static LiDAR transforms from {parent} to {frames}.")
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
