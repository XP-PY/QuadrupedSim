"""ROS inputs and timed output lifecycle for local planning adapters."""

from collections import deque
from copy import deepcopy
import math

from geometry_msgs.msg import PoseStamped, Transform
from nav_msgs.msg import Odometry, Path
import numpy as np
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Header, String
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint

from d1_max_slam.global_planning import checked_pose
from d1_max_slam.global_planning_ros import path_message, pose_values
from d1_max_slam.lidar_extrinsics import LIDAR_FRAMES, load_extrinsics, ros_transform
from d1_max_slam.local_planning import LocalSession, fresh
from d1_max_slam.localization import rigid_pose


def stamp_ns(msg):
    """Read the measurement timestamp without floating-point rounding."""
    return Time.from_msg(msg.header.stamp).nanoseconds


def trajectory_message(trajectory, frame, base, stamp):
    """Encode a timed path or an explicit withdrawal with no trajectory points."""
    msg = MultiDOFJointTrajectory(header=Header(frame_id=frame, stamp=stamp), joint_names=[base])
    if trajectory is not None:
        for ns, (x, y, z, qx, qy, qz, qw) in zip(trajectory.offsets_ns, trajectory.poses):
            transform = Transform()
            transform.translation.x, transform.translation.y, transform.translation.z = x, y, z
            q = transform.rotation
            q.x, q.y, q.z, q.w = qx, qy, qz, qw
            msg.points.append(MultiDOFJointTrajectoryPoint(
                transforms=[transform], time_from_start=Duration(nanoseconds=ns).to_msg(),
            ))
    return msg


def valid_cloud(msg, frame):
    """Require an organized or packed little-endian cloud containing finite XYZ returns."""
    if (msg.header.frame_id != frame or msg.is_bigendian or not msg.width or not msg.height
            or msg.row_step < msg.width * msg.point_step or len(msg.data) != msg.height * msg.row_step):
        return False
    fields = {f.name: f.offset for f in msg.fields
              if f.datatype == PointField.FLOAT32 and f.count == 1 and f.offset + 4 <= msg.point_step}
    if not all(axis in fields for axis in "xyz"):
        return False
    finite = np.ones((msg.height, msg.width), dtype=bool)
    for axis in "xyz":
        values = np.ndarray(finite.shape, dtype="<f4", buffer=msg.data, offset=fields[axis],
                            strides=(msg.row_step, msg.point_step))
        finite &= np.isfinite(values)
    return bool(finite.any())


class LocalPlanningBridge:
    """Own the public ROS contract and isolate each route from superseded results."""

    def __init__(self, node, config, start):
        """Subscribe once and defer backend creation until all required data are available.

        Args:
            node: ROS node with serialized callbacks and the localization clock.
            config: Validated local planning experiment.
            start: Factory taking the route and this bridge. Its result accepts
                update(body, sensor, cloud) and close(), and calls finish or fail
                with its own identity from the same ROS callback group.
        """
        self.node, self.config, self.start = node, config, start
        self.session = LocalSession(config)
        self.sensor_frame = LIDAR_FRAMES["front"]
        self.mount = load_extrinsics(config.extrinsics, config.base_frame)[self.sensor_frame]
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.pending = deque(maxlen=12)
        self.poses = deque(maxlen=12)
        self.body = self.odom = self.sensor = self.cloud = None
        self.run = self.trajectory = self.status = None
        self.upcoming = None
        self.last_now = 0
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.paths = node.create_publisher(Path, "/local_planning/path", retained)
        self.timed = node.create_publisher(MultiDOFJointTrajectory, "/local_planning/trajectory", retained)
        self.states = node.create_publisher(String, "/local_planning/status", retained)
        self.replan = node.create_publisher(Bool, "/local_planning/replan_request", retained)
        self.obstacles = node.create_publisher(PointCloud2, "/local_planning/obstacles", 1)
        node.create_subscription(Path, "/global_planning/path", self._route, retained)
        node.create_subscription(String, "/global_planning/status", self._global, retained)
        node.create_subscription(String, "/localization/status", self._tracking, retained)
        node.create_subscription(PoseStamped, "/localization/pose", self._pose, 1)
        node.create_subscription(Odometry, "/localization/odometry", self._odom, 1)
        registered = config.cloud_source == "registered"
        self.cloud_frame = config.map_frame if registered else self.sensor_frame
        topic = "/localization/cloud" if registered else "/front_lidar"
        node.create_subscription(PointCloud2, topic, self._cloud, qos_profile_sensor_data)
        # Keep supervising the native process even while a simulation is paused.
        node.create_timer(0.04, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._publish("waiting_for_localization")

    def _publish(self, status, trajectory=None):
        """Replace retained outputs on every transition, including loss and cancellation."""
        if status == self.status and trajectory is self.trajectory:
            return
        self.status, self.trajectory = status, trajectory
        stamp = (Time(nanoseconds=trajectory.start_ns) if trajectory else self.node.get_clock().now()).to_msg()
        frame = self.config.map_frame
        self.paths.publish(path_message(trajectory.poses if trajectory else (), frame, stamp))
        self.timed.publish(trajectory_message(trajectory, frame, self.config.base_frame, stamp))
        self.replan.publish(Bool(data=status in ("blocked", "failed", "expired")))
        self.states.publish(String(data=status))

    def close(self):
        """Retire the current backend before accepting callbacks from any replacement."""
        self.upcoming = None
        run, self.run = self.run, None
        if run is not None:
            run.close()

    def _withdraw(self, status):
        """Clear both public outputs before shutting down the current route."""
        self._publish(status)
        self.close()

    def _global(self, msg):
        """Withdraw the current result while another global query is pending."""
        self.session.set_global_status(msg.data)
        if not self.session.succeeded:
            self._withdraw("waiting_for_path")

    def _route(self, msg):
        """Preempt even for an empty or malformed replacement path."""
        self._withdraw("waiting_for_path")
        frame = msg.header.frame_id
        try:
            if any(p.header.frame_id not in ("", frame) for p in msg.poses):
                self.session.route = ()
                raise ValueError("Mixed frames in global path.")
            self.session.set_route(frame, (pose_values(p) for p in msg.poses))
        except ValueError as error:
            self.node.get_logger().warning(str(error))

    def _tracking(self, msg):
        """Require fresh measurements and a new global route after localization loss."""
        self.session.set_tracking(msg.data)
        if not self.session.tracking:
            self._withdraw("waiting_for_localization")
            self.pending.clear()
            self.poses.clear()
            self.body = self.odom = self.sensor = self.cloud = None
            self.tf.clear()

    def _pose(self, msg):
        """Use the fused map pose, never the position from local odometry."""
        if not self.session.tracking:
            return
        try:
            if msg.header.frame_id != self.config.map_frame:
                raise ValueError("Localization pose is outside the planning frame.")
            self.poses.append((stamp_ns(msg), checked_pose(pose_values(msg)), msg))
        except ValueError as error:
            self.poses.clear()
            self.session.pose = None
            self._withdraw("waiting_for_localization")
            self.node.get_logger().warning(str(error))

    def _odom(self, msg):
        """Cache only optional base-frame velocity observations."""
        v = msg.twist.twist.linear
        if (self.session.tracking and msg.child_frame_id == self.config.base_frame
                and all(map(math.isfinite, (v.x, v.y, v.z)))):
            self.odom = msg

    def _cloud(self, msg):
        """Queue scans briefly because a matching TF may arrive after its cloud."""
        if self.session.tracking and valid_cloud(msg, self.cloud_frame):
            self.pending.append(msg)

    def _match(self, now):
        """Allow DDS to deliver poses before /clock and scans before their matching TF."""
        while self.poses and self.poses[0][0] <= now:
            ns, pose, msg = self.poses.popleft()
            if self.session.pose_ns is None or ns >= self.session.pose_ns:
                self.session.pose_ns, self.session.pose, self.body = ns, pose, msg
        for msg in reversed(self.pending):
            ns = stamp_ns(msg)
            if self.session.cloud_ns is not None and ns <= self.session.cloud_ns:
                continue
            if not fresh(ns, now, self.config.cloud_max_age_s):
                continue
            try:
                transform = self.tf.lookup_transform(
                    self.config.map_frame, self.config.base_frame, Time.from_msg(msg.header.stamp),
                ).transform
                p, q = transform.translation, transform.rotation
                sensor = ros_transform(rigid_pose([p.x, p.y, p.z], [q.x, q.y, q.z, q.w]) @ self.mount)
            except (TransformException, ValueError):
                continue
            header = Header(stamp=msg.header.stamp, frame_id=self.config.map_frame)
            self.sensor = Odometry(header=header, child_frame_id=self.sensor_frame)
            self.sensor.pose.pose.position.x = sensor.translation.x
            self.sensor.pose.pose.position.y = sensor.translation.y
            self.sensor.pose.pose.position.z = sensor.translation.z
            self.sensor.pose.pose.orientation = sensor.rotation
            self.cloud, self.session.cloud_ns = msg, ns
            break
        while self.pending and stamp_ns(self.pending[0]) <= (self.session.cloud_ns or 0):
            self.pending.popleft()

    def _tick(self):
        """Check ROS-time freshness, then supply a single live backend with observations."""
        now = self.node.get_clock().now().nanoseconds
        if now < self.last_now:
            self._tracking(String(data="lost"))
            self.session.set_global_status("reset")
        self.last_now = now
        self._match(now)
        reason = self.session.gate(now)
        if reason:
            if reason == "waiting_for_path" and self.status == "failed":
                return
            self._withdraw(reason)
            return
        if self.run is None:
            self._publish("planning")
            self.started = now
            self.run = self.start(self.session.route, self)
        if self.upcoming is not None and self.upcoming.start_ns <= now:
            self.finish(self.run, self.upcoming)
        if self.trajectory is not None and not self.trajectory.valid_at(now):
            self._publish("expired")
        if self.status == "planning" and now - self.started > self.config.planning_timeout_s * 1e9:
            self._publish("blocked")
        body = Odometry(header=self.body.header, child_frame_id=self.config.base_frame)
        body.pose.pose = self.body.pose
        if self.odom is not None and fresh(stamp_ns(self.odom), now, self.config.pose_max_age_s):
            body.twist.twist.linear = deepcopy(self.odom.twist.twist.linear)
        self.run.update(body, self.sensor, self.cloud)

    def finish(self, run, trajectory):
        """Reject late replies and convert a native stop into an empty blocked result."""
        now = self.node.get_clock().now().nanoseconds
        if run is not self.run:
            return
        reason = self.session.gate(now)
        if reason:
            self._withdraw(reason)
            return
        self.upcoming = None
        if trajectory is None:
            self._publish("blocked")
        elif now < trajectory.start_ns <= now + self.config.pose_max_age_s * 1e9:
            # The planner can receive the next /clock tick before this node.
            self.upcoming = trajectory
        elif trajectory.valid_at(now):
            self._publish("active", trajectory)
        else:
            self._publish("expired")

    def fail(self, run, reason):
        """Stop a failed backend and await a new global path before attempting a restart."""
        if run is self.run:
            self.node.get_logger().error(str(reason))
            self.session.route = ()
            self._withdraw("failed")
