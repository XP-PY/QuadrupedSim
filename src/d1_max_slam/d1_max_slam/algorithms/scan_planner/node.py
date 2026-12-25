#!/usr/bin/env python3
"""Run the unmodified SCAN planning executable for one current global route."""

from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import uuid

from ament_index_python.packages import get_package_prefix, PackageNotFoundError
from nav_msgs.msg import Odometry, Path as RosPath
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
import yaml

from d1_max_slam.algorithms.scan_planner.backend import (
    native_parameters, native_runtime, reference_spacing, reference_waypoints, sample_spline, thin_reference,
)
from d1_max_slam.global_planning_ros import path_message
from d1_max_slam.local_planning import local_config
from d1_max_slam.local_planning_ros import LocalPlanningBridge, stamp_ns


class ScanRun:
    """Isolate both planners by route, including the community version without cancellation."""

    def __init__(self, route, bridge):
        """Isolate all route-specific inputs and spline replies under a unique namespace."""
        from scan_planner_msgs.msg import Bspline

        self.node, self.bridge, self.route = bridge.node, bridge, route
        self.sent = False
        self.observed = False
        self.last_cloud = self.last_body = self.last_id = None
        namespace = "/d1_max_slam/scan_" + uuid.uuid4().hex
        self.body = self.node.create_publisher(Odometry, namespace + "/body_pose", 2)
        self.sensor = self.node.create_publisher(Odometry, namespace + "/sensor_pose", 2)
        self.cloud = self.node.create_publisher(PointCloud2, namespace + "/cloud", 2)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path = self.node.create_publisher(RosPath, namespace + "/initial_path", retained if self.node.tron2 else 1)
        self.goal_status = None
        remaps = []
        if self.node.tron2:
            self.goal_status = self.node.create_subscription(
                String, namespace + "/local_goal_status", self._goal_status, retained,
            )
            for topic in ("preempt", "cancel"):
                remaps.extend(["-r", f"/scan_planner/{topic}:={namespace}/{topic}"])
        self.splines = self.node.create_subscription(Bspline, namespace + "/planning/bspline", self._spline, 5)
        self.grid_topic = namespace + "/grid_map/occupancy"
        self.grid = None
        self.process = subprocess.Popen([
            str(self.node.executable), "--ros-args", "-r", "__ns:=" + namespace,
            "--params-file", str(self.node.params_file), *remaps,
        ], env=self.node.worker_env)

    def _goal_status(self, msg):
        """Withdraw rejected paths immediately and keep the bridge's 3D arrival criterion."""
        if not self.sent or self is not self.bridge.run:
            return
        if msg.data in ("GOAL_FAILED", "GOAL_CANCEL"):
            self.bridge.fail(self, f"TRON2 reported {msg.data}.")
        elif msg.data == "GOAL_REACHED":
            # Native XY/Z tolerances allow larger height errors than the D1 contract.
            if self.bridge.session.gate(self.node.get_clock().now().nanoseconds) == "reached":
                self.bridge.finish(self, None)
            else:
                self.bridge.fail(self, "TRON2 stopped before the measured base reached the 3D goal.")

    def _occupancy(self, msg):
        """Confirm that this worker has integrated returns before handing it a route."""
        if self is self.bridge.run and msg.header.frame_id == self.bridge.config.map_frame:
            # The new ROS participant can discover clouds before its first /clock.
            self.observed = self.observed or (bool(msg.width * msg.height) and stamp_ns(msg) > 0)
            self.bridge.obstacles.publish(msg)

    def update(self, body, sensor, cloud):
        """Feed fresh observations and wait for DDS discovery and grid warmup before dispatch."""
        code = self.process.poll()
        if code is not None:
            self.bridge.fail(self, f"SCAN node exited with code {code}.")
            return
        # SCAN scans its full grid for visualization. Request occupied voxels
        # for startup and interested viewers only, without expanding them again.
        if not self.sent or self.bridge.obstacles.get_subscription_count():
            if self.grid is None:
                self.grid = self.node.create_subscription(
                    PointCloud2, self.grid_topic, self._occupancy, qos_profile_sensor_data,
                )
        elif self.grid is not None:
            self.node.destroy_subscription(self.grid)
            self.grid = None
        if not self.sent and (self.body.get_subscription_count() < 2 or not self.sensor.get_subscription_count()
                              or not self.cloud.get_subscription_count() or not self.path.get_subscription_count()
                              or not self.node.count_publishers(self.splines.topic_name)):
            return
        if self.last_body != stamp_ns(body):
            # SCAN uses the linear twist directly as a map-frame trajectory derivative.
            v = body.twist.twist.linear
            rotation = Rotation.from_quat(self.bridge.session.pose[3:])
            v.x, v.y, v.z = rotation.apply([v.x, v.y, v.z]).tolist()
            self.body.publish(body)
            self.last_body = stamp_ns(body)
        if self.last_cloud != stamp_ns(cloud):
            self.sensor.publish(sensor)
            self.cloud.publish(cloud)
            self.last_cloud = stamp_ns(cloud)
        if self.observed and not self.sent:
            # TRON2 checks and aligns the original first point before thinning the route.
            poses = self.route
            if not self.node.tron2:
                sparse = thin_reference(self.route, self.node.spacing_m)
                poses = tuple(reference_waypoints(sparse, self.bridge.session.pose))
            self.node.get_logger().info(
                f"Dispatching SCAN route at {stamp_ns(body) / 1e9:.6f}s on {self.path.topic_name} "
                f"with {len(poses)}/{len(self.route)} waypoints")
            self.path.publish(path_message(poses, body.header.frame_id, body.header.stamp))
            self.sent = True

    def _spline(self, msg):
        """Pass one native spline to the bridge with its own timing and full 3D shape."""
        if not self.sent or (self.last_id is not None and msg.traj_id <= self.last_id):
            return
        self.last_id = msg.traj_id
        try:
            result = sample_spline(
                Time.from_msg(msg.start_time).nanoseconds, msg.order, msg.knots,
                [(p.x, p.y, p.z) for p in msg.pos_pts], self.bridge.config.sample_period_s,
            )
        except ValueError as error:
            self.bridge.fail(self, error)
            return
        self.bridge.finish(self, result)

    def close(self):
        """Reap the native worker and release all route-specific ROS endpoints."""
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.node.destroy_subscription(self.splines)
        if self.goal_status is not None:
            self.node.destroy_subscription(self.goal_status)
        if self.grid is not None:
            self.node.destroy_subscription(self.grid)
        for publisher in (self.body, self.sensor, self.cloud, self.path):
            self.node.destroy_publisher(publisher)


class ScanNode(Node):
    """Validate the upstream installation and write one immutable native parameter file."""

    def __init__(self, directory):
        """Prepare the D1 Max bridge without starting any motion controller."""
        super().__init__("scan_planner_adapter")
        experiment = Path(self.declare_parameter("experiment_config", "").value)
        profile = yaml.safe_load(experiment.read_text(encoding="utf-8"))
        algorithm = profile.get("algorithm")
        self.tron2 = algorithm == "scan_planner_tron2"
        self.executable, self.worker_env = native_runtime(algorithm)
        config = local_config(profile, experiment)
        path = self.declare_parameter("algorithm_config", "").value
        settings = native_parameters(path, config, algorithm)
        self.spacing_m = reference_spacing(path, algorithm)
        try:
            get_package_prefix("scan_planner_msgs")
        except PackageNotFoundError as error:
            raise RuntimeError("Source scripts/d1_max_slam/env.sh after building SCAN.") from error
        self.get_logger().info(f"Using {algorithm} from {self.executable}.")
        self.params_file = Path(directory) / "scan.yaml"
        self.params_file.write_text(yaml.safe_dump({"/**": {"ros__parameters": settings}}), encoding="utf-8")
        self.bridge = LocalPlanningBridge(self, config, ScanRun)


def main():
    """Release the route process before removing the temporary ROS parameters."""
    rclpy.init()
    node = None
    with TemporaryDirectory(prefix="d1_scan_") as directory:
        try:
            node = ScanNode(directory)
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            if node is not None:
                node.bridge.close()
                node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
