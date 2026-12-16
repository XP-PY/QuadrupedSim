#!/usr/bin/env python3
"""Publish KISS-SLAM localization and a global point cloud on ROS 2."""

from concurrent.futures import ThreadPoolExecutor
from math import isfinite
from pathlib import Path
import signal
from threading import Lock

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from d1_max_slam.algorithms.kiss.slam_session import SlamSession
from d1_max_slam.point_cloud import point_cloud, scan_in_base, stamp_ns


class KissSlamNode(Node):
    """Connect a robot's scan and static transforms to upstream KISS-SLAM."""

    def __init__(self):
        """Initialize the estimator, map outputs and on-demand export service."""
        super().__init__("kiss_slam")
        config = Path(self.declare_parameter("config_file", "").value)
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.publish_tf = self.declare_parameter("publish_odom_tf", True).value
        self.output_dir = self.declare_parameter("output_dir", "results/d1_max_slam/kiss_slam").value
        map_period = self.declare_parameter("map_publish_period_s", 10.0).value
        if not isfinite(map_period) or map_period <= 0:
            raise ValueError("map_publish_period_s must be finite and positive.")
        self.map_publish_ns = round(map_period * 1_000_000_000)
        self.last_map_stamp = None
        self.session = SlamSession(config, live=True)
        self.session_lock = Lock()
        self.preview_worker = ThreadPoolExecutor(max_workers=1)
        self.pending_preview = None
        self.save_group = MutuallyExclusiveCallbackGroup()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.odometry = self.create_publisher(Odometry, "/kiss_slam/odometry", 10)
        self.cloud_map = self.create_publisher(
            PointCloud2, "/kiss_slam/map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        # Automatic replay has reliable publishers and can tolerate a backlog
        # during loop optimization. Keep live driving and robot inputs low-latency.
        replay = self.declare_parameter("simulation_replay", False).value
        scan_qos = QoSProfile(depth=64) if replay else qos_profile_sensor_data
        self.create_subscription(PointCloud2, "scan", self.on_scan, scan_qos)
        self.create_service(Trigger, "/kiss_slam/save_map", self.save_map, callback_group=self.save_group)

    def on_scan(self, message):
        """Track a new scan and periodically publish the current global submap assembly."""
        transform = None
        if message.header.frame_id != self.base_frame:
            try:
                transform = self.buffer.lookup_transform(self.base_frame, message.header.frame_id, Time()).transform
            except TransformException:
                self.get_logger().warning("Waiting for LiDAR extrinsics.", throttle_duration_sec=5.0)
                return
        points = scan_in_base(message, transform)
        if not len(points):
            return
        stamp = stamp_ns(message.header.stamp)
        if self.session.stamps and stamp <= self.session.stamps[-1]:
            self.get_logger().warning("Ignoring a non-increasing scan timestamp.", throttle_duration_sec=5.0)
            return
        if self.session.deskew and points.shape[1] != 4:
            self.get_logger().warning("No point times. KISS will skip deskewing.", once=True)
        with self.session_lock:
            pose = self.session.process(points, stamp)
        header = Header(stamp=message.header.stamp, frame_id=self.map_frame)
        odom = Odometry(header=header, child_frame_id=self.base_frame)
        x, y, z = pose[:3, 3]
        qx, qy, qz, qw = Rotation.from_matrix(pose[:3, :3]).as_quat()
        target = odom.pose.pose
        target.position.x, target.position.y, target.position.z = float(x), float(y), float(z)
        target.orientation.x, target.orientation.y = float(qx), float(qy)
        target.orientation.z, target.orientation.w = float(qz), float(qw)
        self.odometry.publish(odom)
        if self.broadcaster is not None:
            tf = TransformStamped(header=header, child_frame_id=self.base_frame)
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = float(x), float(y), float(z)
            tf.transform.rotation = target.orientation
            self.broadcaster.sendTransform(tf)
        if self.last_map_stamp is None or stamp - self.last_map_stamp >= self.map_publish_ns:
            self.publish_map(header)

    def publish_map(self, header):
        """Queue at most one immutable preview without delaying the next scan."""
        stamp = stamp_ns(header.stamp)
        with self.session_lock:
            if self.session.stamps[-1] != stamp:
                return
            if self.pending_preview is not None and not self.pending_preview.done():
                return
            if self.session.scan_map is None:
                self.cloud_map.publish(point_cloud(self.session.map_points(), header.frame_id, header.stamp))
            else:
                nodes = self.session.backend.local_map_graph.local_maps()
                build = self.session.scan_map.prepare_preview(nodes)
                self.pending_preview = self.preview_worker.submit(self._send_preview, build, header)
            self.last_map_stamp = stamp

    def _send_preview(self, build, header):
        """Render a frozen set of submaps and publish it with the matching acquisition time."""
        try:
            self.cloud_map.publish(point_cloud(build(), header.frame_id, header.stamp))
        except (ValueError, RuntimeError) as error:
            self.get_logger().error(f"Map preview failed: {error}")

    def save_map(self, _request, response):
        """Finalize under lock, then rebuild and write while callbacks track new scans."""
        try:
            with self.session_lock:
                export = self.session.prepare_save(Path(self.output_dir).expanduser())
                stamp = self.session.stamps[-1]
            summary, _ = export()
            self.publish_map(Header(stamp=Time(nanoseconds=stamp).to_msg(), frame_id=self.map_frame))
            response.success = True
            response.message = f"Saved {summary['map_points']} map points to {self.output_dir}."
        except (ValueError, OSError, RuntimeError) as error:
            response.success = False
            response.message = str(error)
        return response


def main():
    """Run the ROS bridge and release resources on shutdown."""
    stop_requested = False

    def request_stop(_signum, _frame):
        """Let the executor drain callbacks before invalidating the ROS context."""
        nonlocal stop_requested
        stop_requested = True

    # Humble can shut down the context while a worker is still publishing.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = None
    executor = MultiThreadedExecutor(num_threads=2)
    try:
        node = KissSlamNode()
        executor.add_node(node)
        while rclpy.ok() and not stop_requested:
            executor.spin_once(timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.preview_worker.shutdown()
            node.session.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
