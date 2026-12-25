"""Supervise Dobot SDK tool commands or optional MoveIt joint targets."""

from dataclasses import replace
import json
import math
from pathlib import Path
import signal
import sys
from threading import Thread
import time

from geometry_msgs.msg import PoseStamped, TwistStamped
import rclpy
from rclpy.callback_groups import CallbackGroup
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Joy, JointState
from std_msgs.msg import Int8, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory
import yaml

from . import JOINTS
from .alarms import AlarmRecovery, stationary
from .cartesian import ToolStream
from .dashboard import BACKEND_LABELS, PERIODS, Dashboard, Rejected
from .feedback import quaternion, read_feedback
from .feedback_node import FeedbackNode
from .guard import (
    ArmModel, FEEDBACK_TIMEOUT, Interlock, MAX_ANGULAR, MAX_LINEAR, SERVO_TIMEOUT,
    SERVO_INPUT_TIMEOUT, START_PERCENT, STILL_SPEED, MotionStop, StopCheck, TeachExit, check_positions, joint_limit, target_positions,
)
from .gripper import GripperSession
from .linked_gripper import LinkedGripper
from .recording import Recorder
from .mapping import B, ENABLE, EXIT, LB, MENU, RB, REQUEST, VIEW, GamepadActions, Teleop, ZERO, valid_sample
from .singularity import flange_condition
from .speed import SpeedControl
from .payload import bare_arm_conflict, load_payload, session_profile

PREFIX = "/nova5_hardware"
STATUS_TIMEOUT = 0.15


def message_age(msg):
    """Return seconds since a local, system-clock-stamped input message."""
    stamp = msg.header.stamp
    return (time.time_ns() - stamp.sec * 10**9 - stamp.nanosec) / 1e9


class Polled(CallbackGroup):
    """Keep Servo messages out of the Humble executor, which discards DDS timestamps."""

    def can_execute(self, entity):
        """Reserve these subscriptions for the single control loop."""
        return False


class Hardware(FeedbackNode):
    """Use a dedicated feedback socket as the authoritative state for every command."""

    recorder = None
    gripper = None
    payload = None

    def __init__(self, mode, scene, config, start_limit, backend="servop"):
        """Start disarmed, with no command socket and no initial joint target."""
        super().__init__()
        self.session_mode, self.backend = mode, backend
        self.live = mode == "live"
        port = self.declare_parameter("gripper_port", "").value
        profile = session_profile(self.declare_parameter("payload_file", "").value,
                                  linked=bool(port), live=self.live)
        self.payload = load_payload(profile, self.live)
        if self.payload:
            self.get_logger().info(f"Selected payload from {profile} (kg, mm): {self.payload}. Live: {self.live}")
        self.period = PERIODS[backend]
        self.cartesian = backend == "servop"
        self.continuous_servop = self.declare_parameter("continuous_servop", self.cartesian).value
        if self.continuous_servop and not self.cartesian:
            raise ValueError("Continuous ServoP requires the ServoP backend.")
        self.get_logger().info(f"Hardware mode: {mode}, command interface: {BACKEND_LABELS[backend]}.")
        if self.continuous_servop:
            self.get_logger().info("Continuous ServoP active. Centering holds the target. Release LB to stop.")
        self.model = ArmModel(scene)
        self.tool_stream = ToolStream(self.model) if self.cartesian else None
        if not self.cartesian and (not math.isfinite(start_limit) or start_limit <= 0):
            raise ValueError("Expected a positive, finite Servo start limit.")
        self.start_limit = start_limit
        settings = yaml.safe_load(Path(config).read_text(encoding="utf-8"))
        if port:
            direction = self.declare_parameter("gripper_open", "observe").value
            speed = self.declare_parameter("gripper_speed", 10).value
            if self.live and direction == "observe":
                self.get_logger().warning("Gripper is read-only. LT/RT cannot move the gripper.")
            self.gripper = LinkedGripper(GripperSession(
                settings.copy(), port, direction if self.live else "observe", speed=speed))
            self.gripper_status = self.create_publisher(String, PREFIX + "/gripper", 1)
            self.grip_sample = None
            if self.live and self.cartesian and direction in ("min", "max") and self.gripper.session.mode == "hold":
                self.recorder = Recorder(self.model.limits, self.get_logger())
        settings.update(linear_speed_m_s=MAX_LINEAR, angular_speed_rad_s=MAX_ANGULAR,
                        linear_accel_m_s2=0.04, angular_accel_rad_s2=math.radians(12),
                        input_timeout_s=0.10)
        self.pad = Teleop(settings)
        self.pad.speed_percent = START_PERCENT
        self.speed = SpeedControl(self, self.pad)
        self.dashboard = None
        self.recovery = None
        self.teach_exit = None
        self.stop_check = None
        self.stop_hint = ""
        self.stop_flags = None
        self.sample = None
        self.last_frame = None
        self.epoch = 0
        self.started = None
        self.failure = ""
        self.limited = False
        self.status = 0
        self.resume_stamp = 0
        self.status_time = self.next_twist = -math.inf
        self.actions = GamepadActions(settings["deadzone"], settings["input_timeout_s"])
        self.exit_actions = GamepadActions(settings["deadzone"], settings["input_timeout_s"])
        self.enable_started = -math.inf
        self.disable_requested = False
        self.last_input = -math.inf
        self.resume_after = -math.inf
        self.stopped_at = -math.inf
        self.next_stream = -math.inf
        self.next_graph_check = -math.inf
        self.arm_deadline = None
        self.last_target_frame = None
        self.last_report = self.previous_time = -math.inf
        self.last_candidate_time = -math.inf
        self.label = ""
        self.previous = self.candidate = self.since = None
        self.previous_pose = self.pending_point = None
        self.twist_topic = PREFIX + "/tool_twist" if self.cartesian else "/servo_node/delta_twist_cmds"
        self.twist = self.create_publisher(TwistStamped, self.twist_topic, 1)
        self.display = self.create_publisher(String, PREFIX + "/state", 1)
        joint_topic = "/predicted_joints" if self.cartesian else "/checked_target"
        self.checked = self.create_publisher(JointState, PREFIX + joint_topic, 1)
        if self.cartesian:
            self.checked_pose = self.create_publisher(PoseStamped, PREFIX + "/checked_pose", 1)
        # Keep B events through a blocking EnableRobot reply (5 s at 50 Hz).
        # Only B can be accepted from this backlog. Motion needs fresh input.
        self.create_subscription(Joy, "/nova5_teleop/joy", self._joy, 320 if self.live else 3)
        if not self.cartesian:
            self.start_servo = self.create_client(Trigger, "/servo_node/start_servo")
            self.status_sub = self.create_subscription(
                Int8, "/servo_node/status", self._status, 5, callback_group=Polled())
            self.point_sub = self.create_subscription(
                JointTrajectory, PREFIX + "/candidate", self._point, 1, callback_group=Polled())

    def _reader(self):
        """Drain the socket while waiting for acknowledgements, flagging any lost interval."""
        epoch = 0
        while not self.stopping:
            epoch += 1
            last = -math.inf
            try:
                for frame in read_feedback(self.address):
                    if self.stopping:
                        return
                    now = time.monotonic()
                    if now - last >= FEEDBACK_TIMEOUT:
                        epoch += 1
                    last = now
                    if self.payload:
                        frame = replace(frame, expected_payload=self.payload)
                    self.sample = (epoch, now, frame)
            except (OSError, ValueError) as error:
                self.sample = None
                if not self.stopping:
                    self.get_logger().warning(f"Feedback unavailable: {error}", throttle_duration_sec=5.)
                    time.sleep(1.)

    def _joy(self, msg):
        """End the stream on bad input or release, including between control ticks."""
        now = time.monotonic()
        age = message_age(msg)
        fresh = 0 <= age < self.pad.settings["input_timeout_s"]
        buttons = msg.buttons
        rec = self.recorder
        teaching = self.teach_exit is not None
        if rec and self.dashboard and self.dashboard.owned and not (teaching and self.teach_exit.interrupted):
            valid = fresh and valid_sample(msg.axes, buttons)
            if not (rec.play or rec.action == "play"):
                if valid and now-age >= max(self.resume_after, self.stopped_at):
                    rec.buttons(msg.axes, buttons, teaching or self._can_switch_frame(now), teaching=teaching)
                    if (self.since is None and (buttons[MENU] or buttons[VIEW])
                            and sum(buttons) == buttons[MENU] + buttons[VIEW] + buttons[RB]):
                        buttons = list(buttons)
                        buttons[MENU] = buttons[VIEW] = 0
                elif not valid:
                    rec.cancel()
            if rec.play or rec.action == "play":
                if (not valid or not buttons[RB]
                        or max(map(abs, msg.axes[4:])) > self.pad.settings["deadzone"]):
                    self._halt("replay cancelled")
                    rec.cancel()
                    self.pad.invalidate()
                # Reserve the command stream for replay and preserve manual disable.
                if valid:
                    buttons = [value if i in (RB, B) else 0 for i, value in enumerate(buttons)]
        if self.gripper:
            previous = self.grip_sample
            self.grip_sample = None
            if (fresh and valid_sample(msg.axes, buttons)
                    and not any(buttons[i] for i in range(len(buttons))
                                if i not in (LB, RB, 11, 12, 13, 14))):
                self.grip_sample = (now-age, bool(buttons[LB]), *map(abs, msg.axes[4:]))
            if not self.grip_sample or (previous and self.grip_sample[0] <= previous[0]):
                self.gripper.inhibit()
                self.grip_sample = None
            elif not buttons[LB] and (self.pad.enabled or (teaching and previous and previous[1])):
                # Forward even a one-frame release before a new LB press can overwrite it.
                if not teaching or (not self.teach_exit.interrupted and not self.failure):
                    self.gripper.submit(*self.grip_sample)
        if self.exit_actions.receive(msg.axes, buttons, now-age, fresh) == EXIT:
            self.stopping = True
            return
        available = fresh and now-age >= max(self.resume_after, self.stopped_at)
        if self.teach_exit is not None:
            if available and valid_sample(msg.axes, buttons):
                self.last_input = now-age
            self.teach_exit.receive(msg.axes, buttons, now-age, available)
            return
        # Track LB independently of stick position, including while Stop is pending.
        self.pad.receive(msg.axes, buttons, now-age, fresh and now-age >= self.resume_after,
                         adjustable=self.speed.idle,
                         switchable=available and self._can_switch_frame(now))
        if self.pad.received is not None:
            self.last_input = self.pad.received
        during_enable = self.arm_deadline is not None and self.enable_started <= now-age <= self.resume_after
        if (self.dashboard and (fresh or during_enable) and valid_sample(msg.axes, buttons)
                and buttons[B]):
            self.disable_requested = True
        if self.live:
            self.actions.receive(msg.axes, buttons, now-age, available)
        # A standalone Menu hold only resets the simulator.
        self.pad.reset_requested = False
        self.pad.menu_since = None
        if self.recorder and self.recorder.play:
            if self.pad.received is None or not self.recorder.rb_held:
                self._halt("replay released")
            return
        if not self.pad.enabled or (not any(self.pad.direction) and not self._can_hold_pose()):
            self._halt()

    def _can_switch_frame(self, now):
        """Allow reference changes only at rest between command streams."""
        sample = self.sample
        if (not sample or sample[0] != self.epoch or not 0 <= now-sample[1] < FEEDBACK_TIMEOUT
                or self.since is not None or self.stop_check is not None or self.failure
                or self.arm_deadline is not None or self.recovery is not None or self.disable_requested):
            return False
        frame = sample[2]
        return (frame.mode in (4, 5) and not frame.error
                and max(map(abs, frame.velocity)) <= STILL_SPEED)

    def _can_hold_pose(self):
        """Keep only a previously accepted ServoP target within an uninterrupted LB hold."""
        return (self.continuous_servop and self.pad.enabled and self.since is not None
                and (self.previous_pose is not None or self.pending_point is not None)
                and self.stop_check is None)

    def _poll_servo(self):
        """Inspect the DDS write time because Humble Servo stamps immediate points zero."""
        for sub, depth in ((self.status_sub, 5), (self.point_sub, 1)):
            for _ in range(depth):
                with sub.handle:
                    result = sub.handle.take_message(sub.msg_type, False)
                if result is None:
                    break
                message, info = result
                stamp = info["source_timestamp"]
                if self.arm_deadline and stamp < self.resume_stamp:
                    continue
                if not 0 <= time.time_ns()-stamp < STATUS_TIMEOUT*1e9:
                    # An outage can leave stale Servo messages queued. During
                    # teach recovery only a disable is possible. A new status
                    # is still required before accepting new requests after disable.
                    if self.teach_exit is not None and self.teach_exit.interrupted:
                        continue
                    raise Interlock("STALE SERVO")
                sub.callback(message, stamp)

    def _status(self, msg, stamp):
        """Record Servo stops, treating a joint limit as a monitored pause."""
        self.status = msg.data
        self.status_time = time.monotonic() - (time.time_ns()-stamp) / 1e9
        if msg.data not in (0, 1, 3, 5, 6):
            self.actions.reset()
            self.failure = {2: "SINGULARITY", 4: "COLLISION"}.get(
                msg.data, "SERVO FAULT")

    def _point(self, msg, stamp):
        """Capture one recent Servo sample using DDS write time for zero-stamped paths."""
        if self.since is None:
            return
        if stamp >= self.since:
            self.candidate = (stamp, msg)

    def _send_twist(self, values=ZERO, stamp=None):
        """Publish the ServoJ input or a feedback-stamped ServoP action sample."""
        msg = TwistStamped()
        msg.header.frame_id = self.pad.frame_id
        msg.header.stamp = stamp if stamp is not None else self.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = values[:3]
        msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z = values[3:]
        self.twist.publish(msg)

    def _sync_gripper(self, label, now):
        """Pass only fresh Xbox input accepted by the active owned arm session."""
        sample = self.grip_sample
        teaching = label == "TEACH GRIP" and self.teach_exit is not None
        manual = self.teach_exit is None and label in ("READY", "ENABLED", "HOLD POSE", "SLOW")
        if (not self.live or not self.dashboard or not self.dashboard.owned
                or self.stopping or self.disable_requested or self.failure
                or self.arm_deadline or self.stop_check or not (teaching or manual)
                or not sample or not 0 <= now-sample[0] < self.pad.settings["input_timeout_s"]
                or (manual and (self.pad.received != sample[0] or sample[1] != self.pad.enabled))
                or (teaching and self.last_input != sample[0])):
            self.gripper.inhibit()
            return
        self.gripper.submit(*sample)

    def _show(self, label):
        """Keep the hardware window informed even when output is inhibited."""
        now = time.monotonic()
        if self.gripper:
            if self.recorder and self.recorder.play:
                self.gripper.submit(self.last_input, True, 0., 0., self.recorder.play.target)
            else:
                self._sync_gripper(label, now)
        if self.recorder and self.recorder.data:
            if label == "TEACH GRIP":
                label = "TEACH RECORDING"
            elif label in ("READY", "ENABLED", "HOLD POSE", "SLOW"):
                label = "RECORDING"
        if self.label != label or now - self.last_report >= 0.10:
            if self.label != label:
                self.get_logger().info(label)
            self.display.publish(String(data=label))
            self.speed.report(label)
            if self.gripper:
                self.gripper_status.publish(String(data=json.dumps(self.gripper.status())))
            self.label, self.last_report = label, now

    def _halt(self, reason="input released"):
        """End a stream once and monitor the controller independently of LB."""
        if self.recorder and self.recorder.play:
            self.recorder.cancel()
            self.gripper.inhibit()
            self.pad.invalidate()
        if self.since is not None:
            self.since = self.candidate = self.previous = None
            self.previous_pose = self.pending_point = None
            self.last_target_frame = None
            try:
                self._send_twist()
            finally:
                # Humble Servo can repeat its last joint target for a fresh zero
                # twist. Let it expire and allow one calculation cycle to drain.
                self.next_stream = time.monotonic() + (0. if self.cartesian else self.period + SERVO_INPUT_TIMEOUT)
                if self.pad.enabled and not any(self.pad.direction):
                    reason = "direction centered"
                if self.dashboard and self.dashboard.moving:
                    self.stop_check = StopCheck(
                        time.monotonic(), normal_release=self.cartesian and reason in (
                            "input released", "direction centered") and self.pad.received is not None)
                    self.stop_flags = None
                    self.dashboard.stop()
                    self.get_logger().info(f"Stop sent ({reason}).")

    def _check_stop(self, received, frame):
        """Monitor the stop while inhibiting all input except a disable request."""
        pending = self.dashboard.stop_pending
        try:
            acknowledged = self.dashboard.poll_stop()
        except (OSError, Rejected):
            self.failure = "STOP REPLY"
            raise
        now = time.monotonic()
        elapsed = now - self.stop_check.started
        if pending and acknowledged:
            self.get_logger().info(f"Stop acknowledged after {elapsed:.3f} s.")
        if not self.stop_check.complete(now, received, frame, acknowledged):
            self._show("STOPPING")
            return
        normal_release = self.stop_check.normal_release
        self.stop_check = None
        self.stopped_at = now
        if (not normal_release or self.pad.received is None
                or now-self.pad.received >= self.pad.settings["input_timeout_s"]):
            self.pad.invalidate()
        self.pad.last_tick = None
        self.actions.reset()
        self._show("STOPPING" if self.pad.enabled or self.pad.ready else "RELEASE LB")
        self.get_logger().info(f"Stop confirmed with idle feedback after {elapsed:.3f} s.")

    def _release(self):
        """Attempt to stop and disable only our session, reporting ambiguous outcomes."""
        if self.recorder:
            self.recorder.cancel()
        if self.gripper:
            self.gripper.inhibit()
        self._end_recovery()
        self.pad.invalidate()
        self.actions.reset()
        self.arm_deadline = None
        self.stop_hint = ""
        try:
            self._halt("session release")
        except (OSError, Rejected) as error:
            self._unconfirmed(error)
        finally:
            self.stop_check = None
            if self.dashboard:
                channel, self.dashboard = self.dashboard, None
                try:
                    if channel.owned:
                        self.pad.speed_percent = min(self.pad.speed_percent, START_PERCENT)
                    if self.teach_exit is None:
                        channel.disable()
                    else:
                        # Abandon a manual session without changing brakes under the operator.
                        self.teach_exit = None
                        self.get_logger().warning("Leaving manual mode without sending a disable request.")
                except (OSError, Rejected) as error:
                    self.failure = "DISABLE REPLY"
                    self._unconfirmed(error)
                finally:
                    channel.close()
                    # A sample received before the final command cannot verify its outcome.
                    self.resume_after = time.monotonic()

    def _unconfirmed(self, error):
        """Latch a communication fault without assuming any physical state change."""
        self.failure = self.failure or "CHECK ROBOT"
        self.get_logger().error(f"Command failed. Verify physical controller state: {error}")

    def _check_sources(self, now):
        """Inhibit live control if another ROS stack shares any control topic."""
        if now < self.next_graph_check:
            return
        self.next_graph_check = now + 0.05
        sources = ("/nova5_feedback/joint_states", self.twist_topic)
        pads = self.count_publishers("/nova5_teleop/joy")
        if pads == 0 and self.dashboard and self.dashboard.owned:
            self.last_input = -math.inf
        elif pads != 1:
            raise Interlock("CHECK ROS DOMAIN")
        forbidden = ("/servo_node/delta_joint_cmds",)
        if self.cartesian:
            forbidden += ("/servo_node/status", PREFIX + "/candidate")
        else:
            sources += ("/servo_node/status", PREFIX + "/candidate")
        if any(self.count_publishers(topic) != 1 for topic in sources) or any(
                self.count_publishers(topic) for topic in forbidden):
            raise Interlock("CHECK ROS DOMAIN")

    def _after_fault(self, now, received, frame):
        """Return to disarmed input handling after verified, stationary disable.

        Called after fresh feedback and model checks. Discard even a
        complete enable gesture entered while the previous session was ending.
        Controller alarm recovery runs separately before this transition.
        """
        self.actions.reset()
        if received <= self.resume_after or frame.mode != 4 or frame.enabled:
            self._show(self.failure if self.failure in ("DISABLE REPLY", "COMMAND LOST") else "VERIFY DISABLE")
            return
        if max(map(abs, frame.velocity)) > STILL_SPEED:
            self._show("WAIT STILL")
            return
        if self.status != 0:
            self._show(self.failure)
            return
        if self.live:
            self._check_sources(now)
        self.last_fault = "FEEDBACK GAP" if self.failure == "NO FEEDBACK" else self.failure
        self.get_logger().info(f"Stationary disable confirmed after {self.last_fault}. Waiting for fresh input.")
        self.resume_after = time.monotonic()
        self.pad.invalidate()
        self.failure = ""
        self._show("RELEASE LB")

    def _end_recovery(self):
        """Close a recovery channel without sending any further commands."""
        if self.recovery is not None:
            self.recovery.reset()
            self.recovery = None
            self.alarm_text = ""
            self.resume_after = time.monotonic()
            self.pad.invalidate()

    def _check_recovery(self, frame):
        """Recheck the measured state immediately before either recovery command."""
        self._check_sources(time.monotonic())
        sample = self.sample
        now = time.monotonic()
        if (self.stopping or not sample or sample[0] != self.epoch
                or not 0 <= now-sample[1] < FEEDBACK_TIMEOUT):
            raise Interlock("FEEDBACK GAP")
        latest = sample[2]
        if frame.error and (not latest.safety_stops_released or (latest.enabled and self.recovery.requires_disabled)):
            raise Interlock("CHECK SAFETY")
        if (not stationary(latest) or latest.mode != frame.mode or latest.error != frame.error
                or latest.enabled != frame.enabled):
            raise Interlock("CHECK ROBOT")
        if frame.error and now-self.actions.last >= self.actions.timeout:
            raise Interlock("ALARM RELEASE")

    def _recover_alarm(self, now, received, frame):
        """Process alarm controls only after the original command session has ended."""
        if self.recovery is None:
            self.recovery = AlarmRecovery(self.address, self.actions)
            self.pad.invalidate()
            if self.failure != "CLEAR FAILED":
                self.failure = "ROBOT ALARM"
        try:
            state = self.recovery.update(now, received, frame, self._check_recovery)
        except (OSError, Rejected) as error:
            self._unconfirmed(error)
            state = "DISABLE REPLY" if self.recovery.sent is not None else "CLEAR FAILED"
        if self.recovery.text and self.recovery.text != self.alarm_text:
            self.get_logger().warning("Review the controller alarm on /nova5_feedback/status before clearing.")
        self.alarm_text = self.recovery.text
        if state == "ALARM READY" and self.failure == "CLEAR FAILED":
            state = "CHECK ALARM"
        if state == "CLEARING" and self.label != state:
            self.get_logger().info("ClearError acknowledged. Verifying controller feedback.")
            self.failure = "ROBOT ALARM"
        if state in ("", "DISABLE REQUEST", "CLEAR FAILED", "DISABLE REPLY"):
            if state in ("CLEAR FAILED", "DISABLE REPLY"):
                self.failure = state
            self._end_recovery()
        self._show(state or "RELEASE LB")

    def _operator(self, now, frame):
        """Handle explicit Xbox chords only while disabled and stationary."""
        if not self.live or self.actions.hold not in (REQUEST, ENABLE):
            return False
        if (frame.mode != 4 or frame.enabled or self.pad.enabled or self.pad.received is None
                or now-self.pad.received > 0.10 or max(map(abs, frame.velocity)) > 0.01):
            self.actions.reset()
            return False
        self._check_sources(now)
        if not self.actions.done:
            self._show("HOLD " + self.actions.hold)
            return True
        if self.dashboard is None:
            # Recheck all interlocks after the potentially blocking connection.
            self.dashboard = Dashboard(self.address)
            return True
        if self.stopping or time.monotonic()-self.pad.received > 0.10:
            raise Interlock("TIMING FAULT")
        action = self.actions.hold
        self.actions.reset()
        self.pad.invalidate()
        self._show("TCP REQUEST" if action == REQUEST else "ENABLING")
        if action == REQUEST:
            self.dashboard.request_control()
            self._show("TCP ACCEPTED")
        else:
            self.enable_started = time.monotonic()
            if self.payload:
                self.dashboard.enable(self.payload)
            else:
                self.dashboard.enable()
            # Enable acknowledgements can take seconds. Require all new samples.
            self.resume_after = time.monotonic()
            self.resume_stamp = time.time_ns()
            self.arm_deadline = self.resume_after + 2.
            self.last_input = self.status_time = -math.inf
        return True

    def _motion(self, now, frame, values):
        """Accept each candidate once, only inside a continuous deadman interval."""
        if self.since is None:
            if frame.mode not in (4, 5) or max(map(abs, frame.velocity)) > 0.01:
                raise MotionStop("NOT STATIONARY")
            if self.live:
                self.get_logger().info(
                    f"Motion input started, speed={self.pad.speed_percent}%.")
            self.since = time.time_ns()
            self.previous_time = self.last_candidate_time = now
            self.next_twist = now
        if now-self.last_candidate_time > SERVO_TIMEOUT:
            if self.cartesian and self.live and self.pending_point is not None:
                raise MotionStop("SERVO TIMEOUT", detail="Waiting for ServoP acknowledgement.")
            raise MotionStop("SERVO TIMEOUT")
        if self.cartesian:
            if self.live and self.pending_point is not None:
                if self.dashboard.poll_pose():
                    self._accepted(*self.pending_point)
                    self.pending_point = None
                return
            self._tool_motion(now, frame, values)
            return
        if now >= self.next_twist:
            self._send_twist(values)
            self.next_twist = now + 0.016
        if self.candidate is None or frame.device_ms == self.last_target_frame:
            return
        stamp, trajectory = self.candidate
        self.candidate = None
        if not 0 <= time.time_ns() - stamp <= 50_000_000:
            raise Interlock("STALE TARGET")
        goal = target_positions(trajectory.joint_names, trajectory.points, period=self.period)
        self.last_candidate_time = now
        # Ignore Servo halt points and sub-resolution encoder noise at startup.
        if max(abs(a-b) for a, b in zip(goal, frame.position)) < 2e-6:
            if self.previous is not None and now-self.previous_time >= SERVO_TIMEOUT:
                self.pad.invalidate()
                self._halt("no target change")
                self._show("RELEASE LB")
            return
        self.model.check(frame, goal, self.previous, now-self.previous_time,
                         percent=self.pad.speed_percent, period=self.period)
        self._dispatch(now, frame, goal)

    def _tool_motion(self, now, frame, values):
        """Compose a new target or recheck a fixed one using fresh feedback."""
        if frame.device_ms == self.last_target_frame:
            return
        if self.previous is not None and now-self.previous_time < self.period:
            return
        pose, predicted, bounded = self.tool_stream.step(
            frame, values, self.previous_pose, self.pad.speed_percent, self.pad.speed_scale,
            reference=self.pad.reference, hold=not any(values) and self._can_hold_pose())
        self.limited = any(abs(a-b) > 1e-10 for a, b in zip(values, bounded))
        self._dispatch(now, frame, predicted, pose, bounded)

    def _dispatch(self, now, frame, goal, pose=None, bounded=None):
        """Transmit once in live mode and report accepted targets or preview results."""
        dispatch = time.monotonic()
        if self.stopping or self.failure:
            raise Interlock("TIMING FAULT")
        # A point computed for a previous servo period must not be sent late.
        if not self.cartesian and dispatch-now >= self.period:
            raise MotionStop("TIMING FAULT")
        if self.live:
            sample = self.sample
            if not sample or sample[0] != self.epoch or dispatch-sample[1] >= FEEDBACK_TIMEOUT:
                raise Interlock("FEEDBACK GAP")
            latest = sample[2]
            if (not latest.enabled or latest.mode not in (5, 7) or latest.error or latest.collision
                    or latest.paused or bare_arm_conflict(latest) or latest.tcp is None):
                raise Interlock("CHECK ROBOT")
            if latest is not frame:
                check_positions(goal, self.model.limits, measured=latest.position)
            if self.disable_requested:
                raise Interlock("DISABLE REQUEST")
            if not self.pad.enabled or dispatch-self.last_input >= self.pad.settings["input_timeout_s"]:
                raise MotionStop("NO GAMEPAD")
        if self.cartesian and dispatch-now >= self.period:
            # Keep the last acknowledgement and watchdog timestamp unchanged.
            self.last_target_frame = frame.device_ms
            return
        if self.live:
            if self.cartesian:
                self.dashboard.move_pose(pose)
                self.last_candidate_time = dispatch
                self.pending_point = (now, frame, goal, pose, bounded)
                return
            self.dashboard.move(goal)
        self._accepted(now, frame, goal, pose, bounded)

    def _accepted(self, now, frame, goal, pose, bounded):
        """Publish the accepted target and retain its observation for continuous control."""
        msg = JointState()
        if self.cartesian:
            # Match the exact observation used for this action, including in
            # a bag where the command acknowledgement arrives one frame later.
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(frame.received_ns, 10**9)
            self._send_twist(bounded, msg.header.stamp)
        else:
            msg.header.stamp = self.get_clock().now().to_msg()
        msg.name, msg.position = list(JOINTS), list(goal)
        self.checked.publish(msg)
        if self.cartesian:
            checked = PoseStamped()
            checked.header.stamp = msg.header.stamp
            checked.header.frame_id = "base_link"
            p, q = checked.pose.position, checked.pose.orientation
            p.x, p.y, p.z = (value / 1000 for value in pose[:3])
            q.w, q.x, q.y, q.z = map(float, quaternion(pose[3:]))
            self.checked_pose.publish(checked)
        self.previous_pose = pose
        # Start ServoP spacing after the acknowledgement. Variable send or
        # network delays must not bunch successive points at the controller.
        self.previous, self.previous_time = goal, time.monotonic() if self.cartesian else now
        self.last_target_frame = frame.device_ms
        if self.cartesian:
            self.last_candidate_time = self.previous_time

    def _replay(self, now, frame):
        """Drive one measured joint sequence on the already owned command channel."""
        play = self.recorder.play
        if not self.recorder.rb_held or self.pad.received is None or self.stopping or self.disable_requested:
            raise MotionStop("REPLAY CANCELLED")
        if self.since is None:
            self.since = time.time_ns()
        goal = play.step(now, self.gripper.status())
        if play.done:
            self.recorder.play = None
            self.gripper.inhibit()
            self.pad.invalidate()
            self._halt("replay complete")
            self._show("REPLAY COMPLETE")
            return
        if goal is not None:
            check_positions(goal, self.model.limits)
            self.model.pose(goal)
            sample = self.sample
            stamp = time.monotonic()
            if not sample or sample[0] != self.epoch or stamp-sample[1] >= FEEDBACK_TIMEOUT:
                raise Interlock("FEEDBACK GAP")
            latest = sample[2]
            self.model.measure(latest, compare_tcp=False)
            if not latest.enabled or latest.mode not in (5, 7):
                raise Interlock("CHECK ROBOT")
            if self.stopping or stamp-self.last_input >= self.pad.settings["input_timeout_s"]:
                raise MotionStop("NO GAMEPAD")
            self.dashboard.move(goal)
        self._show(play.phase)

    def _interrupt_teach(self):
        """Keep only manual disable authority on the original idle command socket."""
        if not self.teach_exit.interrupted:
            self.get_logger().warning("Feedback gap during backdrive. Only manual disable can be recovered.")
        self.failure = self.failure or "FEEDBACK GAP"
        if self.recorder:
            self.recorder.cancel()
        if self.gripper:
            self.gripper.inhibit()
        self.teach_exit.feedback_gap()
        self.pad.invalidate()
        self.actions.reset()
        self.disable_requested = False
        self.status_time = -math.inf

    def _teach(self, now, received, frame):
        """Keep arm commands isolated while sampling backdrive and controlling the linked tool."""
        if not self.dashboard.idle_channel():
            raise Interlock("COMMAND LOST")
        healthy = self.cartesian and not self.teach_exit.interrupted and not self.failure
        if healthy or self.teach_exit.pressed is not None:
            self._check_sources(now)
            # Button processing and graph inspection can span another frame.
            # Never carry the request across a gap or back into manual mode.
            sample = self.sample
            now = time.monotonic()
            if not sample or sample[0] != self.epoch or now-sample[1] >= FEEDBACK_TIMEOUT:
                self._interrupt_teach()
                self._show("NO FEEDBACK")
                return
            _, received, frame = sample
        if frame.mode == 4 and not frame.enabled:
            self._release()
            self._show("RELEASE LB")
            return
        if frame.mode not in (5, 6) or frame.error or frame.collision:
            raise Interlock("CHECK ROBOT")
        state = self.teach_exit.update(frame, received, now)
        if healthy and self.recorder:
            if (not frame.enabled or frame.paused or state == "DISABLE REQUEST"
                    or now-self.last_input >= self.pad.settings["input_timeout_s"]):
                self.recorder.cancel()
            else:
                self.recorder.update(now, frame, self.gripper.status(), joint_limit(self.pad.speed_percent),
                                     state == "BACKDRIVE")
                if state == "BACKDRIVE":
                    state = "TEACH GRIP"
        if healthy and state == "B TO DISABLE":
            # TeachExit accepts a release only after the stationary interval.
            if (self.teach_exit.released and self.last_input == self.teach_exit.last_input
                    and 0 <= now-self.last_input < self.pad.settings["input_timeout_s"]):
                self.model.measure(frame, compare_tcp=False)
                self.teach_exit = None
                self.previous = self.previous_pose = self.pending_point = self.last_target_frame = None
                self.pad.invalidate()
                self.pad.last_tick = None
                self.pad.ready = True
                self.pad.received = self.last_input
                self.resume_after = now
                self.actions.reset()
                state = "READY"
            else:
                state = "WAIT STILL"
        if state == "DISABLE REQUEST":
            self.model.measure(frame, stopping=True, percent=self.pad.speed_percent, compare_tcp=not self.cartesian)
            if self.stopping or time.monotonic()-received >= FEEDBACK_TIMEOUT:
                self._interrupt_teach()
                return
            self.teach_exit = None
            self._release()
            if self.failure == "DISABLE REPLY":
                state = self.failure
        self._show(state)

    def _tick(self):
        """Route input loss and joint boundaries through the monitored LB release path."""
        try:
            self._control_tick()
        except MotionStop as stop:
            if self.recorder:
                if self.recorder.play:
                    self.gripper.inhibit()
                self.recorder.cancel()
            self.pad.invalidate()
            self.actions.reset()
            reason = str(stop)
            if stop.detail:
                self.get_logger().warning(f"Motion stopped: {reason} {stop.detail}")
            self.stop_hint = "" if reason == "NO GAMEPAD" else reason
            self._halt(reason)
            self._show(reason)

    def _control_tick(self):
        """Evaluate all interlocks on a steady clock before using any Servo output."""
        now = time.monotonic()
        sample = self.sample
        if not sample or now-sample[1] >= FEEDBACK_TIMEOUT:
            if self.teach_exit is not None:
                self._interrupt_teach()
                self._show("NO FEEDBACK")
                return
            raise Interlock("NO FEEDBACK")
        epoch, received, frame = sample
        if (self.teach_exit is None and frame.mode == 6 and self.dashboard and self.dashboard.owned
                and self.since is None and not self.dashboard.moving and self.stop_check is None
                and self.arm_deadline is None):
            # Carry measured recording through the mode change, never a playback request.
            if self.recorder:
                if self.recorder.play or self.recorder.action == "play":
                    self.recorder.cancel()
                self.recorder.rb_held = False
            if self.gripper:
                self.gripper.inhibit()
                self.grip_sample = None
            self.teach_exit = TeachExit(self.pad.settings["deadzone"])
            self.disable_requested = False
            self.pad.invalidate()
            self.actions.reset()
            self.get_logger().info("Backdrive detected. Arm commands inhibited.")
        if self.disable_requested:
            self.disable_requested = False
            self._release()
            self._show(self.failure or "DISABLE REQUEST")
            return
        if epoch != self.epoch:
            self._end_recovery()
            self.epoch = epoch
            self.arrivals.clear()
            self.pad.invalidate()
            self.actions.reset()
            if self.teach_exit is not None:
                if self.last_frame and frame.device_ms <= self.last_frame.device_ms:
                    raise Interlock("COMMAND LOST")
                self._interrupt_teach()
            elif self.dashboard or self.since:
                raise Interlock("FEEDBACK GAP")
        if self.last_frame is not frame:
            self.last_frame = frame
            self._publish(frame)
        if (self.live and self.dashboard is None and self.teach_exit is None
                and self.since is None and self.stop_check is None
                and (self.recovery is not None or frame.mode == 9 or frame.error)):
            self._recover_alarm(now, received, frame)
            return
        if not self.cartesian:
            self._poll_servo()
        if self.teach_exit is not None:
            self._teach(now, received, frame)
            return
        if self.failure and (self.dashboard is not None or self.since is not None or self.stop_check is not None):
            raise Interlock(self.failure)
        if not self.cartesian:
            if self.started is None:
                if self.start_servo.service_is_ready():
                    self.started = self.start_servo.call_async(Trigger.Request())
                self._show("STARTING SERVO")
                return
            if not self.started.done():
                return
            if not self.started.result().success:
                raise Interlock("START FAILED")
        stopping = self.stop_check is not None
        if stopping:
            flags = (frame.mode, frame.enabled, frame.paused, frame.error,
                     frame.collision, frame.tcp is not None)
            if flags != self.stop_flags:
                self.stop_flags = flags
                self.get_logger().info(
                    f"Stop feedback: mode={frame.mode} enabled={frame.enabled} paused={frame.paused} "
                    f"error={frame.error} collision={frame.collision} valid_tcp={frame.tcp is not None}")
        self.model.measure(frame, stopping=stopping, percent=self.pad.speed_percent,
                           compare_tcp=not self.cartesian)
        if self.arm_deadline and now-self.resume_after < 0.25:
            self._show("ENABLING")
            return
        if not self.cartesian and now-self.status_time > STATUS_TIMEOUT:
            raise Interlock("WAIT SERVO")
        if self.failure:
            self._after_fault(now, received, frame)
            return
        if self.arm_deadline:
            if frame.mode == 5 and frame.enabled:
                self.arm_deadline = None
                self.last_fault = ""
                self.pad.invalidate()
            elif now < self.arm_deadline and frame.mode in (4, 5):
                self._show("ENABLING")
                return
            else:
                raise Interlock("ENABLE FAILED")
        owned = self.dashboard and self.dashboard.owned
        if owned:
            self._check_sources(now)
            if not frame.enabled or (frame.mode not in (5, 7) and not (stopping and frame.mode == 10)):
                raise Interlock("MODE CHANGED")
            if self.recorder and not self.recorder.play and not (
                    self.stop_check and self.recorder.action == "play"):
                self.recorder.update(now, frame, self.gripper.status(),
                                     joint_limit(self.pad.speed_percent), self._can_switch_frame(now))
            if self.stop_check is not None:
                self._check_stop(received, frame)
                return
        elif frame.mode != 4 or frame.enabled:
            raise Interlock("CHECK MODE")
        # Continue polling Stop and checking controller faults even without
        # input. Reconnecting never resumes a held command.
        if owned and now-self.last_input >= self.pad.settings["input_timeout_s"]:
            raise MotionStop("NO GAMEPAD")
        if now < self.next_stream or (owned and self.last_input < self.stopped_at):
            self._show("STOPPING")
            return
        inhibit = ""
        if (not self.cartesian and self.since is None and (owned or not self.live)
                and frame.mode in (4, 5)
                and max(map(abs, frame.velocity)) <= 0.01
                and flange_condition(self.model.model, self.model.data) >= self.start_limit):
            inhibit = "ADJUST POSE"
        state, values = self.pad.tick(now, inhibit)
        if state == "READY":
            self.stop_hint = ""
        elif state == "RELEASE LB" and self.stop_hint:
            state = self.stop_hint
        if self._operator(now, frame):
            return
        if self.live and not owned:
            if self.pad.ready and self.actions.ready:
                state = "MENU+A TO ARM"
            elif self.pad.enabled or state == "READY":
                state = "RELEASE LB"
            self._show(state)
            return
        if self.recorder and self.recorder.play:
            self._replay(now, frame)
            return
        holding = not any(values) and self._can_hold_pose()
        if any(values) or holding:
            if not self.cartesian and self.status == 5:
                raise MotionStop("JOINT LIMIT")
            self._motion(now, frame, values)
            if self.since is None:
                return
        else:
            # Repeated idle zeros make Servo re-stamp pre-teach hold points as
            # new candidates. Only the transition out of motion needs a zero.
            self._halt()
        if not self.live:
            state = {"ENABLED": "CHECKING"}.get(state, state)
            if self.previous is not None:
                state = "TARGET CHECKED"
        if holding:
            state = "HOLD POSE" if self.live else "HOLD PREVIEW"
        if (self.limited if self.cartesian else self.status in (1, 3, 6)) and any(values):
            state = "SLOW"
        self._show(state)

    def run(self):
        """End a faulted session and require fresh manual input after verified disable."""
        Thread(target=self._reader, daemon=True).start()
        if self.gripper:
            self.gripper.start()
        try:
            deadline = time.monotonic()
            while rclpy.ok() and not self.stopping:
                try:
                    if time.monotonic() < deadline:
                        rclpy.spin_once(self, timeout_sec=max(0., deadline-time.monotonic()))
                        continue
                    deadline = time.monotonic() + 0.004
                    self._tick()
                except Interlock as error:
                    if self.since is not None or (self.dashboard and self.dashboard.owned):
                        self.failure = str(error)
                        self.get_logger().error(f"Control interlock before release: {error} {error.detail}".rstrip())
                    elif error.detail and self.label != str(error):
                        self.get_logger().warning(f"Input inhibited: {error} {error.detail}")
                    self._release()
                    # Show current alarms even when an earlier fault ended the session.
                    self._show(self.failure if self.failure == "DISABLE REPLY" else str(error))
                except (OSError, Rejected) as error:
                    self._unconfirmed(error)
                    self._release()
                    self._show(self.failure)
        finally:
            try:
                self._release()
            finally:
                if self.gripper:
                    self.gripper.close()


def main():
    """Launch a preview or explicitly selected live session."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    mode, scene, config, start_limit, backend = sys.argv[1:6]
    node = Hardware(mode, scene, config, float(start_limit), backend)
    signal.signal(signal.SIGINT, node.request_stop)
    signal.signal(signal.SIGTERM, node.request_stop)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
