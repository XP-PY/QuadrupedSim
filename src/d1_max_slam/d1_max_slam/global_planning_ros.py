"""ROS 2 bindings for global planning adapters, independent of any planner."""

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from d1_max_slam.global_planning import PlanningSession


def pose_values(msg):
    """Read a stamped robot pose in XYZ and XYZW order without discarding Z."""
    p, q = msg.pose.position, msg.pose.orientation
    return p.x, p.y, p.z, q.x, q.y, q.z, q.w


def path_message(poses, frame, stamp):
    """Encode a geometric path with one publication stamp, including empty withdrawals."""
    result = Path()
    result.header.frame_id = frame
    result.header.stamp = stamp
    for x, y, z, qx, qy, qz, qw in poses:
        msg = PoseStamped(header=result.header)
        p, q = msg.pose.position, msg.pose.orientation
        p.x, p.y, p.z = x, y, z
        q.x, q.y, q.z, q.w = qx, qy, qz, qw
        result.poses.append(msg)
    return result


class PlanningBridge:
    """Bind a planner adapter to localization, goal, status and path topics."""

    def __init__(self, node, config, submit):
        """Attach to a ROS node whose default callback group serializes the bridge.

        Args:
            node: Adapter node using the same clock as localization.
            config: Validated planning inputs for the map loaded by the adapter.
            submit: Nonblocking callable accepting a PlanRequest. Return the
                same request to finish or fail from a serialized ROS callback.
        """
        self.node = node
        self.session = PlanningSession(config)
        self.submit = submit
        self.last_status = None
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.paths = node.create_publisher(Path, "/global_planning/path", retained)
        self.status = node.create_publisher(String, "/global_planning/status", retained)
        if config.start is None:
            node.create_subscription(String, "/localization/status", self._tracking, retained)
            node.create_subscription(PoseStamped, "/localization/pose", self._pose, 1)
        if config.goal is None:
            node.create_subscription(PoseStamped, "/global_planning/goal", self._goal, 1)
        node.create_timer(0.1, self._tick)
        self._publish()

    def _publish(self):
        """Publish a transition, withdrawing the retained path on every non-success."""
        if self.last_status == self.session.status:
            return
        stamp = self.node.get_clock().now().to_msg()
        self.paths.publish(path_message(self.session.path, self.session.config.map_frame, stamp))
        self.status.publish(String(data=self.session.status))
        self.last_status = self.session.status

    def _tracking(self, msg):
        """Immediately invalidate the old route on a localization state transition."""
        self.session.set_tracking(msg.data)
        self._publish()

    def _pose(self, msg):
        """Cache a live localization pose in the planning frame."""
        stamp = msg.header.stamp
        try:
            self.session.set_pose(msg.header.frame_id, pose_values(msg), stamp.sec + stamp.nanosec * 1e-9)
        except ValueError as error:
            self.node.get_logger().warning(str(error))
        self._publish()

    def _goal(self, msg):
        """Supersede the previous request before sending a new target to the backend."""
        try:
            self.session.set_goal(msg.header.frame_id, pose_values(msg))
        except ValueError as error:
            self.node.get_logger().warning(str(error))
        self._publish()

    def _tick(self):
        """Check pose freshness even while the backend is computing a route."""
        request = self.session.poll(self.node.get_clock().now().nanoseconds * 1e-9)
        self._publish()
        if request is not None:
            try:
                self.submit(request)
            except Exception as error:
                self.fail(request, str(error))

    def finish(self, request, path):
        """Publish a verified map-frame path or report an unreachable goal for None."""
        try:
            self.session.finish(request, path, self.node.get_clock().now().nanoseconds * 1e-9)
        except (ValueError, TypeError) as error:
            self.node.get_logger().error(str(error))
        self._publish()

    def fail(self, request, reason):
        """Expose an adapter failure without treating it as an unreachable goal."""
        if self.session.fail(request):
            self.node.get_logger().error(str(reason))
            self._publish()
