"""Follow one RGB-D grasp through a bounded, monitored pregrasp motion."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager, nullcontext
from dataclasses import asdict, dataclass, replace
import time
from typing import Callable

import numpy as np
from moveit_msgs.msg import RobotState
import rclpy
from rclpy.time import Time
from scipy.spatial.transform import Rotation
import yaml

from visual_grasping.configuration import CAD_TRACKERS, approach_reaches_grasp
from visual_grasping.interfaces import GraspCandidate
from visual_grasping.perception.rgbd import Camera, transform_matrix
from visual_grasping.perception.target_tracking.runtime import TrackerProcess
from visual_grasping.perception.target_tracking.symmetry import equivalent_pose
from visual_grasping.planning_execution.candidate_checks import foreground_clear, lowest_finger_z
from visual_grasping.planning_execution.executor import RosActions
from visual_grasping.planning_execution.planner import FLANGE, TARGET, MoveItPlanner, collision_box, translated
from visual_grasping.planning_execution.target_mesh import TargetMesh


@dataclass(frozen=True)
class Pick:
    """Geometry of a single selected grasp in the MoveIt planning frame.

    Attributes:
        candidate: TCP at contact, including its source, score and image timestamp.
        pregrasp: 4 x 4 TCP pose at the start of Cartesian insertion.
        center_m: XYZ center of the observed target box in meters.
        size_m: Axis-aligned box lengths along XYZ in meters.
        mesh: Registered CAD geometry, or None for a depth-only target.
    """

    candidate: GraspCandidate
    pregrasp: np.ndarray
    center_m: np.ndarray
    size_m: np.ndarray
    mesh: TargetMesh | None = None

    def moved(self, delta, stamp_ns):
        """Apply motion relative to the original observation exactly once."""
        grasp = replace(self.candidate, pose=delta @ self.candidate.pose, stamp_ns=stamp_ns)
        return Pick(grasp, delta @ self.pregrasp,
                    delta[:3, :3] @ self.center_m + delta[:3, 3],
                    np.abs(delta[:3, :3]) @ self.size_m,
                    self.mesh.moved(delta) if self.mesh is not None else None)

    def world_object(self, frame):
        """Return the tracked mesh or the estimated box in the planning frame."""
        if self.mesh is not None:
            return self.mesh.world_object(frame)
        return collision_box(TARGET, frame, self.size_m, translated(self.center_m))


class PauseApproach(RuntimeError):
    """Interrupt the current arm action until observations are usable again."""


class RejectedPick(RuntimeError):
    """Carry an accepted tracking estimate and the reason the current grasp failed."""

    def __init__(self, pick, reason, message):
        """Keep the latest corrected pose, distinct from the unchanged library seed."""
        super().__init__(message)
        self.pick = pick
        self.reason = reason


class ClearanceError(RejectedPick):
    """Reject a tracked pick before descent without treating tracking loss as a retry."""

    def __init__(self, pick, height):
        """Retain the rejected pick and its minimum estimated finger height in meters."""
        super().__init__(pick, "support" if height < .002 else "foreground",
                         "Corrected grasp lacks support or foreground clearance.")
        self.height = float(height)


def pose_error(first, second):
    """Return translation in meters and the shortest rotation in degrees."""
    rotation = Rotation.from_matrix(first[:3, :3].T @ second[:3, :3])
    return float(np.linalg.norm(first[:3, 3] - second[:3, 3])), float(np.degrees(rotation.magnitude()))


class Feedback:
    """Monitor a locked grasp in time order, withholding invalid or stale estimates."""

    def __init__(self, tracker, camera, seed, pick, limits, log, pool, symmetry=None):
        """Lock the selection frame and optional CAD symmetry for this approach."""
        self.pool = pool
        self.tracker = tracker
        self.camera = camera
        self.seed = seed
        self.symmetry = symmetry
        self.stamp = seed.stamp_ns
        self.inference_s = 0.0
        self.delivery_s = None
        self.pick = pick
        self.limits = limits
        self.log = log
        log["seed_stamp_ns"] = self.stamp
        log["fixed_target"] = limits.get("fixed_target", False)
        log["initial_status"] = asdict(tracker.last_status)

    def sample(self, phase):
        """Log fresh tracking relative to registration and return the control target.

        The static ablation uses the original geometry with the current exposure
        timestamp. Tracking diagnostics and freshness checks still use every frame.
        """
        clock = self.camera.node.get_clock()
        # Reserve the previous inference time for the next update. A fixed queue
        # cutoff can starve the controller when the viewer delays camera delivery.
        now = clock.now().nanoseconds
        budget = max(0.0, self.limits["max_frame_age_s"] - self.inference_s)
        if self.delivery_s is not None:
            # Prefer a new exposure to an older buffered image. Allow one spin
            # interval of scheduling jitter around the fastest measured delivery.
            budget = min(budget, self.delivery_s + 0.01)
        after = max(self.stamp, now - int(budget * 1e9) if phase == "moving" else now)
        timeout = (self.limits["max_frame_age_s"] if phase == "moving"
                   else self.limits["recovery_timeout_s"])
        try:
            frame = self.camera.capture(self.seed.frame, after, timeout=timeout)
        except TimeoutError as error:
            # Let the monitored action stop before waiting for recovery at rest.
            self.log["capture_timeouts"] = self.log.get("capture_timeouts", 0) + 1
            self.log["last_capture_error"] = str(error)
            raise PauseApproach(str(error)) from error
        self.stamp = frame.stamp_ns
        arrival_age = max(0.0, (clock.now().nanoseconds - self.stamp) * 1e-9)
        if phase != "moving":
            self.delivery_s = arrival_age if self.delivery_s is None else min(self.delivery_s, arrival_age)
        started = time.monotonic()
        pending = self.pool.submit(self.tracker.update, frame, timeout=timeout)
        # Keep capture-time TF, camera queues and the simulated clock current during GPU inference.
        while not pending.done():
            rclpy.spin_once(self.camera.node, timeout_sec=0.01)
        estimate = pending.result()
        self.inference_s = time.monotonic() - started
        age = max(self.inference_s, (clock.now().nanoseconds - self.stamp) * 1e-9)
        record = dict(phase=phase, stamp_ns=self.stamp, age_s=round(age, 4),
                      arrival_age_s=round(arrival_age, 4), inference_s=round(self.inference_s, 4),
                      **asdict(self.tracker.last_status))
        self.log["samples"].append(record)
        record["stale"] = age > self.limits["max_frame_age_s"]
        if estimate is None or record["stale"]:
            raise PauseApproach(f"Unusable tracking frame ({record['state']}, {age:.3f} s).")
        if self.symmetry:
            # Preserve the original measurement independently of the commanded pose.
            raw = estimate.planning_from_reference
            record["raw_planning_from_object"] = raw.tolist()
            estimate = equivalent_pose(estimate, self.symmetry, self.seed)
            record["equivalent_rotation_deg"] = pose_error(raw, estimate.planning_from_reference)[1]
        delta = estimate.motion_from(self.seed)
        if not np.isfinite(delta).all():
            raise RuntimeError("Non-finite target motion.")
        record["motion_from_seed"] = delta.tolist()
        corrected = self.pick.moved(delta, self.stamp)
        distance, angle = pose_error(self.pick.candidate.pose, corrected.candidate.pose)
        record.update(
            translation_m=distance, rotation_deg=angle, center_m=corrected.center_m.tolist(),
            over_limit=distance > self.limits["max_translation_m"] or angle > self.limits["max_rotation_deg"],
        )
        if self.log["fixed_target"]:
            return self.pick.moved(np.eye(4), self.stamp)
        return corrected

    def stationary(self, phase):
        """Allow tracker-native recovery only while the arm is stationary."""
        deadline = time.monotonic() + self.limits["recovery_timeout_s"]
        while True:
            try:
                pick = self.sample(phase)
            except PauseApproach as error:
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"Target tracking did not recover in time. {error}") from error
                continue
            if time.monotonic() > deadline:
                raise RuntimeError("Tracking update exceeded the stationary wait limit.")
            return pick

    def aligned(self, first, second):
        """Check motion at the TCP, not the translation of a frame at a distant origin."""
        distance, angle = pose_error(first, second)
        return (distance <= self.limits["position_tolerance_m"]
                and angle <= self.limits["rotation_tolerance_deg"])


@dataclass
class Approach:
    """Common inputs to an approach with optional closure under MPC.

    Attributes:
        planner: MoveIt interface for the current planning frame.
        executor: Controller action clients.
        camera: Wrist RGB-D stream and transform buffer.
        pick: Locked pick geometry at the initial observation.
        initial_plan: Selected travel, insertion and optional carry plan for this grasp.
        config: Resolved control and perception parameters.
        tool: Metric dimensions of the simulated gripper.
        background: Non-target points in the planning frame, shaped (N, 3).
        report: Mutable diagnostics for this attempt.
        stage: Callback to record a state transition.
        finish: Check the remaining path. Omit insertion if already at the grasp.
        reselect: Optional live CAD fallback called after the controller has stopped.
        close_gripper: Close and record the result when tracking continues into contact.
        preflight_start: Arm state used to plan the selected travel path, if available.
    """

    planner: MoveItPlanner
    executor: RosActions
    camera: Camera
    pick: Pick
    initial_plan: tuple
    config: dict
    tool: dict
    background: np.ndarray
    report: dict
    stage: Callable
    finish: Callable
    reselect: Callable | None = None
    close_gripper: Callable | None = None
    preflight_start: RobotState | None = None

    def measured_tcp(self):
        """Return the most recent measured TCP transform in the planning frame."""
        flange = self.camera.buffer.lookup_transform(self.planner.frame, FLANGE, Time())
        return transform_matrix(flange) @ self.planner.flange_from_tcp

    def check_clearance(self, current):
        """Reject a corrected pick that would hit the table or observed background."""
        pose = current.candidate.pose
        support = self.config["support_z_m"]
        height = lowest_finger_z(pose, self.tool["max_gap_m"], self.tool) - support
        if (height < 0.002 or
                not foreground_clear(self.background, pose, current.pregrasp, self.tool, support)):
            raise ClearanceError(current, height)

    def complete(self, feedback, current):
        """Verify the tracked target and run only the insertion still required before closing."""
        self.check_clearance(current)
        target = current.world_object(self.planner.frame)
        self.planner.apply(objects=[target])
        descend, carry = self.finish(current, target)
        final = feedback.stationary("verify")
        if not feedback.aligned(current.candidate.pose, final.candidate.pose):
            return None
        self.check_clearance(final)
        if approach_reaches_grasp(self.config):
            if descend is not None:
                raise RuntimeError("The approach controller already completed insertion.")
            if not feedback.aligned(self.measured_tcp(), final.candidate.pose):
                return None
        elif descend is None:
            raise RuntimeError("Missing planned insertion trajectory.")
        feedback.log["verified_stamp_ns"] = final.candidate.stamp_ns
        feedback.log["planned_stamp_ns"] = current.candidate.stamp_ns
        feedback.tracker.finish()
        if descend is not None:
            self.stage("descent")
            self.executor.move(descend)
        return current, carry


@contextmanager
def tracking(ctx, observation, target, scene, mesh, registration):
    """Keep one tracker and one registration alive across corrections and grasp changes."""
    config, pick, planner = ctx.config, ctx.pick, ctx.planner
    ctx.stage("tracking")
    try:
        settings = yaml.safe_load(config["tracking_config"].read_text(encoding="utf-8"))
        limits = {**settings["approach"], **config[config["control_strategy"]]}
        retries = limits["max_replans"]
        if type(retries) is not int or retries < 0:
            raise ValueError("max_replans must be a nonnegative integer.")
        for key in ("max_translation_m", "max_rotation_deg", "position_tolerance_m",
                    "rotation_tolerance_deg", "recovery_timeout_s", "max_frame_age_s"):
            if not np.isfinite(limits[key]) or limits[key] <= 0:
                raise ValueError(f"{key} must be finite and positive.")
    except (TypeError, KeyError, yaml.YAMLError) as error:
        raise ValueError(f"Invalid tracking configuration: {error}") from error
    backend = config["target_tracker"]
    if backend in CAD_TRACKERS and mesh not in settings["foundationpose"]["meshes"]:
        raise ValueError("CAD tracking requires a known mesh key for this target.")
    log = ctx.report["tracking"] = dict(
        backend=backend, mesh=mesh if backend in CAD_TRACKERS else None,
        replans=0, pauses=0, samples=[], seed_tcp=pick.candidate.pose.tolist(),
    )
    planner.finger_contact(False)
    # Re-registering a symmetric object can change axes and invalidate the chosen TCP.
    stream = nullcontext(registration[0]) if registration else TrackerProcess(settings, mesh, scene, backend)
    with stream as tracker, ThreadPoolExecutor(max_workers=1) as pool:
        seed = registration[1] if registration else tracker.initialize(observation, target)
        symmetry = config.get("preset_symmetry") if registration else None
        feedback = Feedback(tracker, ctx.camera, seed, pick, limits, log, pool, symmetry)
        planner.state()
        ctx.stage("approach")
        yield feedback
