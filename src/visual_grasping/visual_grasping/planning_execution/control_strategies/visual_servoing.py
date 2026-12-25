"""Position-based visual servoing with the ROS 2 Humble MoveIt Servo node."""

from contextlib import contextmanager
from threading import Lock, Thread
import time

from geometry_msgs.msg import TwistStamped
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from std_msgs.msg import Float64, Int8
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from visual_grasping.configuration import servo_to_grasp
from visual_grasping.perception.rgbd import transform_matrix
from visual_grasping.planning_execution.candidate_checks import offset
from visual_grasping.planning_execution.planner import FLANGE, NoPlan
from visual_grasping.planning_execution.ros_calls import service
from ..path import joint_path, path_model
from .feedback import PauseApproach, pose_error


def bounded(vector, maximum):
    """Limit a velocity norm without changing its direction."""
    return vector * (maximum / max(maximum, np.linalg.norm(vector)))


def velocity(current, goal, options):
    """Compute the spatial flange velocity in planning-frame m/s and rad/s."""
    linear = goal[:3, 3] - current[:3, 3]
    angular = Rotation.from_matrix(goal[:3, :3] @ current[:3, :3].T).as_rotvec()
    return (bounded(options["linear_gain"] * linear, options["max_speed_m_s"]),
            bounded(options["angular_gain"] * angular, options["max_angular_speed_rad_s"]))


class StallMonitor:
    """Detect sustained collision scaling with no appreciable motion at the TCP."""

    def __init__(self, limits):
        """Start with no observation window."""
        self.limits = limits
        self.anchor = None

    def update(self, now, scale, measured, goal, phase):
        """Return evidence of a stall, ignoring normal alignment and in-place rotation."""
        limits = self.limits
        distance, angle = pose_error(measured, goal)
        if (scale is None or not 0 < scale < limits["stall_scale"]
                or (distance <= limits["position_tolerance_m"]
                    and angle <= limits["rotation_tolerance_deg"])):
            self.anchor = None
            return None
        if self.anchor is not None:
            first, pose, previous, last = self.anchor
            shift, turn = pose_error(pose, measured)
            if (phase == previous and 0 <= now - last <= 150_000_000
                    and shift < limits["stall_translation_m"] and turn < limits["stall_rotation_deg"]):
                self.anchor = first, pose, phase, now
                elapsed = (now - first) * 1e-9
                if elapsed >= limits["stall_window_s"]:
                    return dict(phase=phase, stamp_ns=now, seconds=elapsed, scale=scale,
                                translation_m=shift, rotation_deg=turn, remaining_m=distance)
                return None
        self.anchor = now, measured.copy(), phase, now
        return None


class ServoLoop:
    """Stream flange velocities on a dedicated executor independent of tracker latency."""

    def __init__(self, ctx, feedback):
        """Create a private TF listener and timer without taking control of the arm."""
        self.ctx = ctx
        self.options = feedback.limits
        self.log = feedback.log
        self.log.setdefault("servo_commands", 0)
        self.log.setdefault("servo_updates", [])
        self.log.setdefault("servo_status", {})
        self.log.setdefault("watchdog_holds", 0)
        self.node = rclpy.create_node(
            "visual_grasp_servo", use_global_arguments=False,
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.buffer = Buffer(node=self.node)
        self.listener = TransformListener(self.buffer, self.node)
        self.publisher = self.node.create_publisher(TwistStamped, "/servo_node/delta_twist_cmds", 1)
        self.node.create_subscription(Int8, "/servo_node/status", self._status, 10)
        self.node.create_subscription(Float64, "/servo_node/collision_velocity_scale", self._scale, 10)
        self.scale = None
        self.scale_stamp = None
        self.monitor = StallMonitor(self.options)
        self.stall = None
        self.lock = Lock()
        self.command = None
        self.failure = None
        self.started = False
        self.node.create_timer(1.0 / self.options["control_frequency_hz"], self._tick)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = Thread(target=self.executor.spin, daemon=True)

    def _status(self, message):
        """Latch a Servo halt until the task aborts, including transient collisions."""
        with self.lock:
            key = str(message.data)
            statuses = self.log["servo_status"]
            statuses[key] = statuses.get(key, 0) + 1
            if self.started and message.data in (-1, 2, 4, 5):
                self.failure = f"MoveIt Servo halted with status {message.data}."
                self._publish()

    def _scale(self, message):
        """Require fresh, uninterrupted low collision scaling for stall recovery."""
        with self.lock:
            self.scale = float(message.data)
            now = self.node.get_clock().now().nanoseconds
            if (self.scale_stamp is None or now - self.scale_stamp > 150_000_000
                    or not 0 < self.scale < self.options["stall_scale"]):
                self.monitor.anchor = None
            self.scale_stamp = now

    def _publish(self, linear=None, angular=None):
        """Send one stamped twist, defaulting to zero for stopped or invalid input."""
        msg = TwistStamped()
        msg.header.frame_id = self.ctx.planner.frame
        msg.header.stamp = self.node.get_clock().now().to_msg()
        if linear is not None:
            msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = map(float, linear)
            msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z = map(float, angular)
        self.publisher.publish(msg)

    def _tick(self):
        """Close the arm loop against fresh TF and stop on expired visual feedback."""
        with self.lock:
            if self.command is None or self.failure:
                return
            goal, stamp, deadline, record = self.command
            now = self.node.get_clock().now().nanoseconds
            try:
                tf = self.buffer.lookup_transform(self.ctx.planner.frame, FLANGE, Time())
                if abs(now - Time.from_msg(tf.header.stamp).nanoseconds) > 150_000_000:
                    raise RuntimeError("Expired flange feedback during servoing.")
                if (now - stamp) * 1e-9 > self.options["max_frame_age_s"] or time.monotonic() > deadline:
                    # Hold between slow inferences. Only a fresh frame may resume motion.
                    self.command = None
                    self.log["watchdog_holds"] += 1
                    self._publish()
                    return
                current = transform_matrix(tf)
                tcp = self.ctx.planner.flange_from_tcp
                scale = (self.scale if self.scale_stamp is not None
                         and 0 <= now - self.scale_stamp <= 150_000_000 else None)
                self.stall = self.monitor.update(now, scale, current @ tcp, goal @ tcp, record["phase"])
                if self.stall:
                    self.command = None
                    self.log.setdefault("servo_stalls", []).append(self.stall)
                    self._publish()
                    return
                linear, angular = velocity(current, goal, self.options)
                if not np.isfinite(np.r_[linear, angular]).all():
                    raise RuntimeError("Invalid servo velocity.")
            except (TransformException, ValueError, RuntimeError) as error:
                self.failure = str(error)
                self._publish()
                return
            if "linear_m_s" not in record:
                record.update(linear_m_s=linear.tolist(), angular_rad_s=angular.tolist(),
                              flange_m=current[:3, 3].tolist(), command_stamp_ns=now)
            self._publish(linear, angular)
            self.log["servo_commands"] += 1

    def target(self, current, tcp, phase):
        """Replace the last visual target atomically, preserving the locked grasp."""
        with self.lock:
            if self.failure:
                raise RuntimeError(self.failure)
            if self.stall:
                raise NoPlan("Servo stalled under collision scaling.", "servo_stall")
            stamp = current.candidate.stamp_ns
            record = dict(phase=phase, stamp_ns=stamp, goal_tcp_m=tcp[:3, 3].tolist())
            if self.scale is not None:
                record["collision_scale"] = self.scale
            self.log["servo_updates"].append(record)
            deadline = time.monotonic() + self.options["max_frame_age_s"]
            self.command = (self.ctx.planner.flange_pose(tcp), stamp, deadline, record)

    def halt(self):
        """Clear the live target before the next timer tick and request a stop."""
        with self.lock:
            self.command = None
            self._publish()

    def trigger(self, name):
        """Call a bounded Servo control service on the synchronous task node."""
        node = self.ctx.planner.node
        client = node.create_client(Trigger, "/servo_node/" + name)
        try:
            result = service(node, client, Trigger.Request(), seconds=4.0)
            if not result.success:
                raise RuntimeError(f"{name} failed: {result.message}")
        finally:
            node.destroy_client(client)

    @contextmanager
    def active(self):
        """Exclusively own trajectory streaming until the controller is paused."""
        self.thread.start()
        try:
            deadline = time.monotonic() + 4.0
            while not (self.publisher.get_subscription_count() and
                       self.buffer.can_transform(self.ctx.planner.frame, FLANGE, Time())):
                if time.monotonic() >= deadline:
                    raise RuntimeError("Missing MoveIt Servo input subscriber or arm TF.")
                time.sleep(0.02)
            self.trigger("start_servo")
            try:
                self.started = True
                yield
            finally:
                self.started = False
                self.halt()
                # Give the output filter time to publish its finite hold sequence.
                time.sleep(0.25)
                self.trigger("stop_servo")
                # A latched fatal status always takes precedence over a recoverable stall.
                if self.failure:
                    raise RuntimeError(self.failure)
                if self.stall:
                    raise NoPlan("Servo stalled under collision scaling.", "servo_stall")
        finally:
            self.executor.shutdown()
            self.thread.join()
            self.node.destroy_node()


class TravelGuide:
    """Advance a bounded look-ahead along the planned TCP path using measured progress."""

    def __init__(self, poses, options):
        """Keep the waypoint order, even for paths that bend back towards the start."""
        self.poses = poses
        self.index = 0
        self.radius = options["lookahead_m"]
        self.angle = np.degrees(options["lookahead_rad"])

    def target(self, measured, latest):
        """Follow the path locally and blend in the live pregrasp near the endpoint."""
        while self.index < len(self.poses) - 1:
            distance, angle = pose_error(measured, self.poses[self.index])
            if distance >= self.radius or angle >= self.angle:
                break
            self.index += 1
        if self.index == len(self.poses) - 1:
            return latest, True
        waypoint = self.poses[self.index].copy()
        final = self.poses[-1]
        # Apply small frame-to-frame corrections without rotating the entire
        # detour about a moving object. Large changes require another plan.
        shift = latest[:3, 3] - final[:3, 3]
        turn = Rotation.from_matrix(latest[:3, :3] @ final[:3, :3].T).as_rotvec()
        if np.linalg.norm(shift) > self.radius or np.linalg.norm(turn) > np.radians(self.angle):
            raise PauseApproach("Tracked pregrasp left the guidance corridor.")
        weight = self.index / (len(self.poses) - 1)
        waypoint[:3, 3] += weight * shift
        waypoint[:3, :3] = Rotation.from_rotvec(weight * turn).as_matrix() @ waypoint[:3, :3]
        return waypoint, False


def travel_guide(ctx, initial, feedback):
    """Convert a fresh MoveIt detour into planning-frame waypoints for Servo."""
    if feedback.limits.get("travel_mode") != "guided":
        return None
    start = ctx.planner.state()
    if feedback.aligned(ctx.measured_tcp(), initial.pregrasp):
        return None
    model = path_model(ctx.planner)
    plan = ctx.planner.segment("pregrasp", initial.pregrasp, start)
    joints = joint_path(start, plan, model.names())
    poses = np.asarray(model.forward(joints)) @ ctx.planner.flange_from_tcp
    feedback.log.setdefault("guide_samples", []).append(len(poses))
    return TravelGuide(poses, feedback.limits)


def follow(ctx, feedback, loop, deadline, guide=None):
    """Track intermediate waypoints and require stable alignment at the actual endpoints."""
    full = servo_to_grasp(ctx.config)
    handoff = 0.0 if full else feedback.limits["handoff_m"]
    phase = "travel"
    stable = 0
    while time.monotonic() < deadline:
        current = feedback.sample("moving")
        ctx.check_clearance(current)
        measured = ctx.measured_tcp()
        endpoint = True
        if phase == "travel":
            goal = current.pregrasp
            if guide is not None:
                goal, endpoint = guide.target(measured, goal)
        else:
            pose = current.candidate.pose
            goal = pose if full else offset(pose, -handoff * pose[:3, 2])
        loop.target(current, goal, phase)
        if endpoint and feedback.aligned(measured, goal):
            stable += 1
        else:
            stable = 0
        if stable < 2:
            continue
        if phase == "insertion":
            return current, goal
        if not full and np.linalg.norm(current.pregrasp[:3, 3] - current.candidate.pose[:3, 3]) <= handoff:
            return current, goal
        phase = "insertion"
        stable = 0
        # The planned finger corridor may intersect the target's collision geometry.
        ctx.planner.finger_contact(True)
        ctx.planner.apply(objects=[current.world_object(ctx.planner.frame)])
    raise RuntimeError("Servo approach did not converge before the deadline.")


def planned_travel(ctx, feedback, budget):
    """Execute monitored MoveIt travel before handing off to Servo."""
    def monitor():
        """Abort coarse travel if the locked reference becomes unusable."""
        feedback.sample("moving")

    for attempt in range(budget + 1):
        feedback.log["replans"] = attempt
        initial = feedback.stationary("preplan")
        ctx.check_clearance(initial)
        ctx.planner.finger_contact(False)
        ctx.planner.apply(objects=[initial.world_object(ctx.planner.frame)])
        travel = ctx.planner.segment("pregrasp", initial.pregrasp, ctx.planner.state(),
                                     scale=feedback.limits.get("approach_scale"))
        try:
            ctx.executor.move(travel, monitor=monitor)
            return attempt
        except PauseApproach:
            feedback.log["pauses"] += 1
    raise RuntimeError("Coarse travel did not recover before the Servo handoff.")


def execute(ctx, feedback):
    """Stream Servo commands from observation or the historical planned pregrasp.

    Stop the stream before checking the remaining path. Full servoing may
    proceed directly to closure only after a fresh measured alignment check.
    """
    mode = ctx.config["control_strategy"]
    budget = feedback.limits["max_replans"]
    travel = "planned" if mode == "visual_servoing" else feedback.limits.get("travel_mode", "direct")
    feedback.log["travel_mode"] = travel
    feedback.log["planned_travel"] = travel == "planned"
    feedback.log["planned_insertion"] = not servo_to_grasp(ctx.config)
    attempt = planned_travel(ctx, feedback, budget) if travel == "planned" else 0
    ctx.stage("servo")
    deadline = time.monotonic() + feedback.limits["timeout_s"]
    for retry in range(attempt, budget + 1):
        feedback.log["replans"] = retry
        initial = feedback.stationary("preplan")
        ctx.check_clearance(initial)
        ctx.planner.finger_contact(False)
        ctx.planner.apply(objects=[initial.world_object(ctx.planner.frame)])
        if time.monotonic() >= deadline:
            raise RuntimeError("Servo approach exceeded the configured time limit.")
        guide = travel_guide(ctx, initial, feedback)
        loop = ServoLoop(ctx, feedback)
        try:
            with loop.active():
                current, goal = follow(ctx, feedback, loop, deadline, guide)
        except PauseApproach:
            feedback.log["pauses"] += 1
            if retry == budget:
                raise RuntimeError("Tracking did not recover before the Servo handoff.")
            continue
        ctx.planner.state()
        measured = ctx.measured_tcp()
        if not feedback.aligned(measured, goal):
            continue
        endpoint = "servo_endpoint_mm" if servo_to_grasp(ctx.config) else "handoff_mm"
        feedback.log[endpoint] = round(pose_error(measured, current.candidate.pose)[0] * 1000, 2)
        result = ctx.complete(feedback, current)
        if result:
            return result
    raise NoPlan("Servo alignment did not converge within the correction limit.", "alignment")
