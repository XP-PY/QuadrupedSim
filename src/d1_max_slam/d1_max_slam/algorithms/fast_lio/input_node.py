#!/usr/bin/env python3
"""Publish one timed Airy cloud stream for upstream FAST-LIO."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

from d1_max_slam.algorithms.fast_lio.points import POINT_DTYPE, convert_scan


class AiryInput(Node):
    """Bridge PointCloud2 encodings without transforming the sensor frame or IMU."""

    def __init__(self):
        """Subscribe to the selected Airy and advertise the upstream input."""
        super().__init__("fast_lio_input")
        self._sensor = self.declare_parameter("sensor", "simulation").value
        self._fields = [
            PointField(name=name, offset=offset, count=1,
                       datatype=PointField.UINT16 if name == "ring" else PointField.FLOAT32)
            for name, (_, offset) in POINT_DTYPE.fields.items()
        ]
        self._publisher = self.create_publisher(PointCloud2, "points", qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "scan", self._publish, qos_profile_sensor_data)

    def _publish(self, message):
        """Re-encode valid scans and report rejected input without guessing point times."""
        try:
            start_ns, points = convert_scan(message, self._sensor)
        except (TypeError, ValueError) as error:
            self.get_logger().warning(f"Skipping Airy scan. {error}", throttle_duration_sec=2.0)
            return
        cloud = PointCloud2(
            height=1, width=len(points), fields=self._fields, is_bigendian=False,
            point_step=points.itemsize, row_step=points.nbytes, is_dense=True,
            data=points.tobytes(),
        )
        cloud.header.frame_id = message.header.frame_id
        cloud.header.stamp.sec, cloud.header.stamp.nanosec = divmod(start_ns, 1_000_000_000)
        self._publisher.publish(cloud)


def main():
    """Spin the input bridge until ROS shuts down and release its endpoints."""
    rclpy.init()
    node = AiryInput()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
