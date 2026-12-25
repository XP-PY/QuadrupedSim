"""Execute a rolling MoveIt reference directly through the trajectory controller."""

import time

from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetPlanningScene
import numpy as np
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.duration import Duration
from rclpy.serialization import serialize_message
from rclpy.time import Time
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ...tool_geometry import position_for_gap
from ..path import path_model
from ..planner import FINGERS, TARGET, NoPlan, allow_pairs
from ..candidate_checks import direct_grasp
from ..goal_path import reusable_grasp
from ..ros_calls import service
from .feedback import ClearanceError, PauseApproach, pose_error
from .forecast import TargetForecast
from .ik_interp_mpc import IKInterpolationMPC
from .mpc import PathMPC, Reference, ReplanRequired, collision_samples, tcp_kinematics
from .replanning import ApproachRetries, ReferenceProgress, approach_budget


def motion_limits(planner, names, options, *, scale=1.):
    """Cap both velocity and acceleration at the running MoveIt group's limits."""
    keys = [f"robot_description_planning.joint_limits.{name}.max_{field}"
            for field in ("velocity", "acceleration") for name in names]
    client = planner.node.create_client(GetParameters, "/move_group/get_parameters")
    try:
        values = service(planner.node, client, GetParameters.Request(names=keys)).values
    finally:
        planner.node.destroy_client(client)
    limits = np.array([v.double_value for v in values]).reshape(2, len(names))
    if not np.isfinite(limits).all() or np.any(limits <= 0):
        raise RuntimeError("Missing or invalid MoveIt joint limits for trajectory execution.")
    return (np.minimum(scale * limits[0], options["max_velocity_rad_s"]),
            np.minimum(scale * limits[1], options["max_acceleration_rad_s2"]))


def ordered(message, names):
    """Extract measured joint positions and velocities in planning-model order."""
    indices = [message.name.index(name) for name in names]
    if len(message.velocity) != len(message.name):
        raise RuntimeError("Tracking requires measured joint velocities.")
    return np.asarray(message.position)[indices], np.asarray(message.velocity)[indices]


def target_delta(anchor, current):
    """Move the scene's registered CAD or translate the original depth box."""
    if anchor.mesh is not None:
        return current.mesh.supported_pose() @ np.linalg.inv(anchor.mesh.supported_pose())
    delta = np.eye(4)
    delta[:3, 3] = current.center_m - anchor.center_m
    return delta


def goal_for(pick, phase):
    """Select the tracked TCP goal for this phase without changing the grasp."""
    return pick.pregrasp if phase == "pregrasp" else pick.candidate.pose


class RollingControl:
    """Run a single phase while the task node spins during camera inference."""

    closing = holding = closed = False
    forecast = None
    pose_adapter = None
    contact_scene = None

    def __init__(self, ctx, feedback, phase, anchor, start, plan, caps, publisher, tcp, corrector=None):
        """Freeze the phase's collision policy and build the joint-space problem."""
        self.ctx = ctx
        self.node = ctx.planner.node
        self.options = feedback.limits
        self.log = feedback.log
        self.model = path_model(ctx.planner)
        self.names = self.model.names()
        self.phase = phase
        self.anchor = anchor
        self.publisher = publisher
        q, _ = ordered(start.joint_state, self.names)
        self.reference = Reference(plan, self.names, q)
        self.caps = caps
        self.corrector = corrector if phase == "pregrasp" else None
        self.corrected_goal = None
        if self.corrector is None:
            controller = IKInterpolationMPC if ctx.config["control_strategy"] == "ik_interp_mpc" else PathMPC
            self.problem = controller(self.options, self.model.position_limits(), *caps, self.reference, tcp)
        if (ctx.config["control_strategy"] == "ik_interp_mpc"
                and self.options.get("prediction") == "kalman"):
            self.forecast = TargetForecast(self.options)
        self.progress = 0.
        self.stamp = None
        self.previous = None
        self.error = None
        self.last_tick = None
        self.step = Duration(seconds=self.options["step_s"]).to_msg()
        scene = service(self.node, ctx.planner.get_service, GetPlanningScene.Request()).scene
        self.model.snapshot(serialize_message(scene))
        if phase == "grasp":
            # Keep the whole arm clear of the target until the closure gate.
            allow_pairs(scene.allowed_collision_matrix, [(link, TARGET) for link in FINGERS], True)
            self.contact_scene = serialize_message(scene)
        if self.options.get("command_space") == "servop":
            from ..pose_command import SimulationServoP

            self.pose_adapter = SimulationServoP(tcp, ctx.planner.flange_from_tcp, self.model.position_limits())

    def update(self, current):
        """Update the scene and, in GPU travel mode, refresh the joint reference."""
        # Account for time spent in inference even if the simulation clock stalls.
        age = self.log["samples"][-1]["age_s"]
        self.expires = time.monotonic() + self.options["max_frame_age_s"] - age
        self.ctx.check_clearance(current)
        self.goal = goal_for(current, self.phase)
        self.delta = target_delta(self.anchor, current)
        self.stamp = current.candidate.stamp_ns
        if self.forecast is not None:
            self.forecast.observe(self.goal, self.stamp)
        if self.corrector is not None and self.needs_correction():
            state = self.ctx.planner.joints
            q, v = ordered(state, self.names)
            opening = state.position[state.name.index("left_finger_joint")]
            started = time.monotonic()
            ref = self.corrector.correct(self, current, q, v, opening)
            # Replace the path and the associated linearization together. Retain
            # the preceding velocity for the first acceleration constraint.
            self.problem = PathMPC(self.options, self.model.position_limits(), *self.caps, ref, None)
            self.corrector.log["corrections"][-1].update(
                refresh_ms=round((time.monotonic() - started) * 1000, 3),
                prior_remaining_s=round(self.reference.duration - self.progress, 4),
                duration_s=round(ref.duration, 4),
                joint_travel_rad=float(np.linalg.norm(np.asarray(ref.path(ref.duration)).ravel() - q)),
            )
            self.reference = ref
            self.progress = 0.
            self.corrected_goal = self.goal.copy()

    def needs_correction(self):
        """Avoid restarting the path on camera jitter, tightening at the endpoint."""
        if self.corrected_goal is None:
            return True
        distance, angle = pose_error(self.goal, self.corrected_goal)
        if self.progress >= self.reference.duration:
            return (distance > self.options["position_tolerance_m"] / 2
                    or angle > self.options["rotation_tolerance_deg"] / 2)
        return (distance > self.options["update_translation_m"]
                or angle > self.options["update_rotation_deg"])

    def hold_position(self):
        """Freeze the arm on first contact, independently of the bilateral lift gate."""
        contact = self.ctx.executor.contact
        now = self.node.get_clock().now().nanoseconds
        if self.options.get("hold_on_contact"):
            if contact.touched(now):
                if not self.holding:
                    contact.log["arm_hold_ns"] = now
                self.holding = True
        elif contact.stable(now):
            self.holding = True
        return self.holding

    def tick(self):
        """Latch errors until the current inference completes and the timer stops."""
        if self.error is not None:
            return
        try:
            if self.closing and self.hold_position():
                # Continue checking the measured arm and closing hand without
                # chasing a pose that can now be biased by contact or occlusion.
                state = self.ctx.planner.joints
                now = self.node.get_clock().now().nanoseconds
                if state is None or abs(now - Time.from_msg(state.header.stamp).nanoseconds) > 150_000_000:
                    raise RuntimeError("Joint feedback expired while holding contact.")
                q, _ = ordered(state, self.names)
                opening = state.position[state.name.index("left_finger_joint")]
                if not self.model.valid_horizon(q[None, :], opening, self.delta):
                    raise RuntimeError("Collision or joint limit violation during contact.")
                return
            self.step_once()
        except Exception as exc:
            self.error = exc

    def step_once(self):
        """Solve and collision-check a full window, publishing only its first position."""
        now = self.node.get_clock().now().nanoseconds
        state = self.ctx.planner.joints
        if state is None or abs(now - Time.from_msg(state.header.stamp).nanoseconds) > 150_000_000:
            raise PauseApproach("MPC joint feedback expired.")
        # Every command ends at a finite position after one step. No old horizon
        # is queued if vision stalls, a solve fails, or the task stops spinning.
        if (now - self.stamp) * 1e-9 > self.options["max_frame_age_s"] or time.monotonic() > self.expires:
            self.log["watchdog_holds"] += 1
            self.previous = self.last_tick = None
            return
        measured, speed = ordered(state, self.names)
        dt = self.problem.dt
        started = time.monotonic()
        if self.last_tick is None or (now - self.last_tick) * 1e-9 > 2 * dt:
            self.previous = speed
            self.problem.last = None
        goals = (self.forecast.horizon(now, dt, self.problem.n)
                 if self.forecast is not None else self.goal)
        positions, targets, speeds, progress = self.problem.solve(
            measured, self.progress, goals, self.previous,
        )
        wire = None
        if self.pose_adapter is not None:
            wire, resolved = self.pose_adapter.checked_step(targets[0], measured)
            targets = targets.copy()
            targets[0] = resolved
        solved = time.monotonic()
        opening = state.position[state.name.index("left_finger_joint")]
        # Check the full position targets too. If the stream stops, the last
        # target remains active beyond the fraction reached in a single tick.
        envelope = np.stack([targets, positions], axis=1).reshape(-1, len(measured))
        samples = collision_samples(measured, envelope)
        if not self.model.valid_horizon(samples, opening, self.delta):
            raise ReplanRequired("Predicted MPC path violates collision or joint limits.", kind="horizon")
        if self.closing and not self.model.valid_closure(targets[:1], self.stroke, self.delta):
            raise ReplanRequired("The next MPC command obstructs the finger sweep.")
        checked = time.monotonic()
        cost = checked - started
        finished = self.node.get_clock().now().nanoseconds
        wall = time.monotonic()
        limit = self.options["max_frame_age_s"]
        # The ROS clock may advance in jumps during a tick. Keep both clocks
        # and every triggered guard, including overlapping frame expirations.
        if cost > dt or wall > self.expires or (finished - self.stamp) * 1e-9 > limit:
            self.log.setdefault("mpc_deadline_misses", []).append(dict(
                phase=self.phase, stamp_ns=now, observation_ns=self.stamp,
                progress_s=self.progress, duration_s=self.reference.duration,
                solve_ms=round(1000 * (solved - started), 3),
                check_ms=round(1000 * (checked - solved), 3),
                solve_check_ms=round(1000 * cost, 3), step_ms=1000 * dt,
                ros_age_before_ms=(now - self.stamp) / 1e6,
                ros_age_after_ms=(finished - self.stamp) / 1e6,
                wall_remaining_before_ms=round(1000 * (self.expires - started), 3),
                wall_remaining_after_ms=round(1000 * (self.expires - wall), 3),
                max_frame_ms=1000 * limit, compute_overrun=cost > dt,
                frame_expired_wall=wall > self.expires,
                frame_expired_ros=(finished - self.stamp) * 1e-9 > limit,
            ))
            raise PauseApproach("MPC prediction exceeded the command deadline.")
        if not self.publisher.get_subscription_count():
            raise RuntimeError("The arm controller is not subscribed to MPC commands.")
        point = JointTrajectoryPoint(positions=targets[0].tolist(), time_from_start=self.step)
        self.publisher.publish(JointTrajectory(joint_names=self.names, points=[point]))
        self.last_tick = now
        self.previous = speeds[0]
        before, self.progress = self.progress, float(progress[0])
        interpolate_ik = isinstance(self.problem, IKInterpolationMPC)
        self.log["mpc_steps"].append(dict(
            phase="closure" if self.closing else self.phase, stamp_ns=now, observation_ns=self.stamp, progress_s=self.progress,
            duration_s=self.reference.duration, path_rate=(self.progress - before) / dt,
            reference_rad=(self.problem.current if interpolate_ik else np.array(self.reference.path(before)).ravel()).tolist(),
            measured_rad=measured.tolist(), goal_tcp=self.goal.tolist(),
            solve_ms=round(1000 * (solved - started), 3),
            check_ms=round(1000 * (checked - solved), 3),
            solve_check_ms=round(cost * 1000, 3), checked_samples=len(samples),
            command_rad_s=self.previous.tolist(), target_rad=targets[0].tolist(),
            predicted_rad=positions[0].tolist(),
        ))
        if self.phase == "grasp":
            flange = self.model.forward(measured[None, :])[0]
            self.log["mpc_steps"][-1]["measured_tcp_m"] = (flange @ self.ctx.planner.flange_from_tcp)[:3, 3].tolist()
        if wire is not None:
            self.log["mpc_steps"][-1]["servop_mm_deg"] = wire
        if self.forecast is not None:
            distance, angle = pose_error(self.goal, goals[-1])
            self.log["mpc_steps"][-1].update(
                forecast_mm=distance * 1000, forecast_deg=angle, forecast_now=goals[0].tolist())
        if interpolate_ik:
            self.log["mpc_steps"][-1].update(
                reference_rate=self.problem.rate, correction_rad=float(np.max(np.abs(self.problem.correction))))

    def close_on_target(self, feedback, current):
        """Track until the configured handoff, then require sustained bilateral load.

        Check the live closing sweep before dispatch. Once the fingers start,
        no controller retry or grasp reselection is allowed.
        """
        ctx = self.ctx
        state = ctx.planner.joints
        now = self.node.get_clock().now().nanoseconds
        if state is None or abs(now - Time.from_msg(state.header.stamp).nanoseconds) > 150_000_000:
            raise PauseApproach("Stale joint state before closure.")
        ctx.report["preclosure_gap_m"] = ctx.executor.require_open(RobotState(joint_state=state))
        q, _ = ordered(state, self.names)
        gap = ctx.tool["max_gap_m"] - ctx.tool["min_gap_m"]
        widths = np.linspace(ctx.tool["max_gap_m"], ctx.tool["min_gap_m"], int(np.ceil(gap / .002)) + 1)
        self.stroke = np.array([position_for_gap(ctx.tool, w) for w in widths])
        if self.contact_scene is not None:
            self.model.snapshot(self.contact_scene)
        if not self.model.valid_closure(q[None, :], self.stroke, self.delta):
            raise ReplanRequired("The live closing sweep is obstructed.", kind="closure_sweep")
        if (time.monotonic() >= self.expires
                or (self.node.get_clock().now().nanoseconds - self.stamp) * 1e-9 > self.options["max_frame_age_s"]):
            raise PauseApproach("Expired image before MPC closure.")
        actual = ctx.measured_tcp()
        if not feedback.aligned(actual, current.candidate.pose):
            raise ReplanRequired("TCP left the closure tolerance.")
        ctx.report["approach_error_m"] = pose_error(actual, current.candidate.pose)[0]
        self.log.update(verified_stamp_ns=self.stamp, planned_stamp_ns=self.stamp)
        self.closing = True
        last = current

        def monitor():
            """Refresh the target until the selected contact gate holds the arm."""
            nonlocal last
            if self.error:
                raise self.error
            if self.hold_position():
                rclpy.spin_once(self.node, timeout_sec=.005)
                return
            try:
                observed = feedback.sample("moving")
            except PauseApproach:
                if not self.hold_position():
                    raise
                return
            if self.error:
                raise self.error
            if self.hold_position():
                return
            if not feedback.aligned(ctx.measured_tcp(), observed.candidate.pose):
                raise RuntimeError("TCP left the alignment tolerance during finger closure.")
            self.update(observed)
            last = observed

        try:
            ctx.close_gripper(monitor)
            if self.error:
                raise self.error
        except (PauseApproach, ReplanRequired, NoPlan, ClearanceError) as exc:
            raise RuntimeError(f"MPC closure interrupted: {exc}") from exc
        finally:
            self.holding = True
        feedback.tracker.finish()
        self.closed = True
        return last

    def run(self, feedback, deadline):
        """Advance until two visual frames agree, then let the final command settle."""
        self.update(feedback.stationary("preplan"))
        watchdog = (ReferenceProgress(time.monotonic(), self.options)
                    if self.phase == "grasp" and self.options.get("adaptive_timeout") else None)
        timer = self.node.create_timer(self.problem.dt, self.tick)
        stable = 0
        try:
            while time.monotonic() < deadline:
                current = feedback.sample("moving")
                if self.error is not None:
                    raise self.error
                self.update(current)
                if watchdog and watchdog.stalled(time.monotonic(), self.progress, self.reference.duration):
                    raise ReplanRequired("MPC reference stopped advancing.", kind="progress_stalled")
                aligned = (self.progress >= self.reference.duration
                           and feedback.aligned(self.ctx.measured_tcp(), goal_for(current, self.phase)))
                stable = stable + 1 if aligned else 0
                if stable >= 2:
                    if (self.phase in ("descent", "grasp") and self.options.get("closure") == "follow"
                            and self.ctx.config["control_strategy"] == "ik_interp_mpc"):
                        return self.close_on_target(feedback, current)
                    return current
            self.log.setdefault("mpc_approach_timeouts", []).append(dict(
                phase=self.phase, progress_s=self.progress, duration_s=self.reference.duration,
                aligned_frames=stable, goal_tcp=self.goal.tolist(), observation_ns=self.stamp,
                commands=len(self.log["mpc_steps"]), timeout_s=self.budget_s,
            ))
            raise RuntimeError(f"MPC timed out during {self.phase}.")
        finally:
            self.node.destroy_timer(timer)
            # Let the finite final command expire before planning another arm motion.
            end = self.node.get_clock().now().nanoseconds + int((self.problem.dt + 0.06) * 1e9)
            timeout = time.monotonic() + 1.
            while self.node.get_clock().now().nanoseconds < end:
                if time.monotonic() >= timeout:
                    raise RuntimeError("Simulation clock stopped during the MPC hold.")
                rclpy.spin_once(self.node, timeout_sec=.01)


def checked_tcp(planner, model):
    """Check local kinematics against the measured arm state before any path correction."""
    try:
        tcp = tcp_kinematics(planner.path_urdf, model.names(), planner.flange_from_tcp)
    except ImportError as exc:
        raise RuntimeError("Install CasADi in the ROS Python environment.") from exc
    q, _ = ordered(planner.state().joint_state, model.names())
    expected = model.forward(q[None, :])[0] @ planner.flange_from_tcp
    if not np.allclose(np.asarray(tcp(q)), expected, atol=1e-6, rtol=0.):
        raise RuntimeError("The local TCP transform disagrees with MoveIt.")
    return tcp


def execute(ctx, feedback, *, corrector=None):
    """Follow one grasp reference or the historical two-stage path."""
    options, log = feedback.limits, feedback.log
    planner = ctx.planner
    model = path_model(planner)
    caps = motion_limits(planner, model.names(), options)
    tcp = checked_tcp(planner, model)
    log.setdefault("mpc_steps", [])
    log.setdefault("mpc_interruptions", [])
    log.setdefault("watchdog_holds", 0)
    log["mpc_horizon"] = options["horizon"]
    log["mpc_step_s"] = options["step_s"]
    interpolate_ik = ctx.config["control_strategy"] == "ik_interp_mpc"
    log["mpc_backend"] = "ik_interp_osqp" if interpolate_ik else "csnlp_daqp"
    log["mpc_position_response"] = 1. if interpolate_ik else options["position_response"]
    if interpolate_ik:
        log["prediction"] = options.get("prediction", "none")
    log["mpc_joints"] = model.names()
    publisher = planner.node.create_publisher(JointTrajectory, "/nova5_group_controller/joint_trajectory", 1)
    started = time.monotonic()
    deadline = started + options["timeout_s"]
    phase = "grasp" if direct_grasp(ctx.config) else "pregrasp"
    retries = ApproachRetries(ctx, options, phase)
    log["command_space"] = options.get("command_space", "joint")
    log["direct_grasp"] = phase == "grasp"
    try:
        for retry in range(options["max_replans"] + 1):
            if time.monotonic() >= deadline:
                raise RuntimeError("MPC exceeded its approach timeout.")
            try:
                while True:
                    goal = None
                    anchor = feedback.stationary("preplan")
                    ctx.check_clearance(anchor)
                    planner.finger_contact(phase == "descent")
                    planner.apply(objects=[anchor.world_object(planner.frame)])
                    start = planner.state()
                    goal = goal_for(anchor, phase)
                    if not feedback.aligned(ctx.measured_tcp(), goal):
                        plan = None
                        if (phase == "grasp" and retry == 0 and options.get("reuse_preflight")
                                and ctx.config.get("grasp_generator") == "preset"):
                            plan = reusable_grasp(ctx, feedback, model, start, goal)
                        if plan is None:
                            plan = planner.segment(phase, goal, start, scale=options["approach_scale"])
                        loop = RollingControl(ctx, feedback, phase, anchor, start, plan, caps, publisher, tcp,
                                              corrector)
                        if phase == "grasp" and options.get("adaptive_timeout"):
                            # A longer replacement path can increase the budget, never reset its clock.
                            budget = approach_budget(options, loop.reference.duration)
                            deadline = max(deadline, started + budget)
                            log.setdefault("mpc_references", []).append(dict(
                                index=ctx.report.get("candidate", {}).get("index"),
                                duration_s=loop.reference.duration, budget_s=deadline - started,
                                progress_lag_rad=options["progress_lag_rad"], retry=retry,
                            ))
                        loop.budget_s = deadline - started
                        # Do not replay a rejected grasp or an interrupted descent.
                        first_step = len(log["mpc_steps"])
                        final = loop.run(feedback, deadline)
                        if loop.closed:
                            if phase == "grasp":
                                # Restrict withdrawal to the final measured section of
                                # this attempt, never reverse the long OMPL journey.
                                closed = ctx.measured_tcp()[:3, 3]
                                samples = log["mpc_steps"]
                                for i in range(len(samples) - 1, first_step - 1, -1):
                                    row = samples[i]
                                    if row["phase"] == "closure":
                                        continue
                                    distance = np.linalg.norm(np.asarray(row["measured_tcp_m"]) - closed)
                                    if distance > options["terminal_distance_m"]:
                                        first_step = i + 1
                                        break
                            log["insertion_start_step"] = first_step
                            return final, None
                    current = feedback.stationary("verify")
                    if not feedback.aligned(ctx.measured_tcp(), goal_for(current, phase)):
                        raise ReplanRequired("MPC endpoint changed after stopping.")
                    if phase == "pregrasp":
                        phase = "descent"
                        continue
                    result = ctx.complete(feedback, current)
                    if result is not None:
                        return result
                    raise ReplanRequired("MPC grasp changed during carry validation.")
            except (PauseApproach, ReplanRequired) as exc:
                log["pauses"] += 1
                event = retries.interruption(phase, retry, exc, goal)
                log["mpc_interruptions"].append(event)
                if event["decision"] == "abort":
                    raise RuntimeError(f"MPC tracking unavailable: {exc}") from exc
                if event["decision"] == "reject_stalled":
                    raise NoPlan(f"Repeated {event['kind']} failure without TCP progress. {exc}",
                                 "mpc_stalled") from exc
                if event["decision"] == "reject":
                    raise NoPlan(str(exc), "mpc_replan") from exc
                log["replans"] += 1
    finally:
        planner.node.destroy_publisher(publisher)
