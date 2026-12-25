"""Simulation-only motion profiles and validation against independent telemetry."""

import math
from collections import Counter
import csv
import json
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from .metrics import pose_error, reference_pose
from .protocol import CONTACT_TIMESTEP_S


# Base deltas are (world Y in meters, yaw in degrees). The wrist, arm and
# gripper move together. The table and the free bodies stay in world coordinates.
BASE_PROFILES = {
    "base_translation": (0.005, 0.0),
    "base_rotation": (0.0, 1.0),
    "base_combined": (0.005, 1.0),
}
CONDITIONS = ("static", "shift_y20", *BASE_PROFILES)


BASE_CONDITIONS = ("static", *BASE_PROFILES)
BASE_SETTINGS = {
    "translation_amplitude_m": .005, "rotation_amplitude_deg": 1., "frequency_hz": .25,
    "start": "arm_motion", "end": "gripper_closed",
}


def isolate_mount(model, base):
    """Prevent a prescribed moving base from rubbing against its fixed mounting face.

    GSO uses a separate pedestal. The PickPlace stand has the legacy tabletop
    name. Reserve two bits for this single interface, preserving collisions
    with the arm, tool, movable objects and the rest of the scene.
    """
    foot = base.find("geom[@name='base_link_collision']")
    support = model.find("worldbody/geom[@name='arm_pedestal']")
    if support is None:
        support = model.find("worldbody/geom[@name='tabletop']")
    if foot is None or support is None:
        return
    # The generated scenes use default (1, 1), tool (2, 1) and visual (0, 0)
    # groups. Do not silently change collision policy in a custom scene.
    def mask(geom):
        """Read the contact bits used by the generated, explicit MJCF geometry."""
        return int(geom.get("contype", "1")), int(geom.get("conaffinity", "1"))

    if mask(foot) != (1, 1) or mask(support) != (1, 1):
        raise ValueError("Expected default contact masks on the base and mounting face.")
    for geom in model.iter("geom"):
        if geom is foot or geom is support:
            continue
        kind, accepts = mask(geom)
        for bit in (4, 8):
            if bool((kind | accepts) & 1) != bool((kind & 3) or (accepts & bit)):
                raise ValueError("Mount mask would change another contact pair.")
    for geom, kind in ((foot, "4"), (support, "8")):
        geom.set("contype", kind)
        geom.set("conaffinity", "3")


def prepare_motion_scene(model, directory):
    """Insert the measured base axes into a private MJCF tree for simulation or replay.

    Args:
        model: Parsed scene root to update in place before compilation.
        directory: Original directory for resolving relative asset paths.
    """
    base = model.find("worldbody/body[@name='dummy_link']/body[@name='base_link']")
    if base is None or model.find(".//joint[@name]") is not base.find(".//joint[@name]"):
        raise ValueError("Motion trials require the fixed Nova 5 as the first articulated body.")
    # MuJoCo 3.12 normalizes Newton convergence by the inertia of the solver
    # island. The two prescribed axes below add about 2e6 to that scale, even
    # at rest. Preserve contact accuracy without weakening the gripper's
    # stall test. A 1 ms physics step also resolves the linked pads at contact.
    option = model.find("option")
    if option is None:
        option = ET.SubElement(model, "option")
    for field, limit in (("tolerance", 1e-14), ("timestep", CONTACT_TIMESTEP_S)):
        if field not in option.attrib or float(option.get(field)) > limit:
            option.set(field, str(limit))
    isolate_mount(model, base)
    # Large reflected inertias isolate the commanded fixture from arm reaction forces.
    for index, (name, kind, axis) in enumerate((
        ("evaluation_y", "slide", "0 1 0"), ("evaluation_yaw", "hinge", "0 0 1"),
    )):
        base.insert(index, ET.Element("joint", name=name, type=kind, axis=axis, armature="1e6"))
    for key in model.findall("keyframe/key"):
        for field in ("qpos", "qvel"):
            if field in key.attrib:
                key.set(field, "0 0 " + key.get(field))
    for item in model.iter():
        if "file" in item.attrib:
            item.set("file", str((directory / item.get("file")).resolve()))


def validate_settings(settings):
    """Validate the physical units and supported trigger events of a base trial."""
    if not isinstance(settings, dict) or set(settings) != set(BASE_SETTINGS):
        raise ValueError("Specify exactly the five base_disturbance fields in preset_motion_v1.")
    if settings["start"] != "arm_motion" or settings["end"] != "gripper_closed":
        raise ValueError("Base motion must span arm_motion through gripper_closed.")
    for key in ("translation_amplitude_m", "rotation_amplitude_deg", "frequency_hz"):
        value = settings[key]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"Expected a finite positive value for {key}.")
    return settings


def periodic_plan(base, now, settings):
    """Schedule continuous sway in simulation seconds, leaving the stop time open."""
    validate_settings(settings)
    plan = schedule(None, None, base, now)
    plan.pop("duration_s")
    plan.update(profile="periodic_sine_cubed", period_s=1. / settings["frequency_hz"],
                stop_s=None, xy_m=[0., 0. if base == "base_rotation" else settings["translation_amplitude_m"]],
                yaw_deg=0. if base == "base_translation" else settings["rotation_amplitude_deg"])
    return plan


def stop_command(plan, now, closed_ns):
    """Record the shutdown event and schedule a one-second smooth return to rest."""
    from rclpy.time import Time
    from trajectory_msgs.msg import MultiDOFJointTrajectory

    stop = max(now, (closed_ns or 0) * 1e-9) + .08
    plan.update(stop_s=stop, duration_s=stop + 1. - plan["start_s"], gripper_closed_ns=closed_ns,
                end_reason="gripper_closed" if closed_ns is not None else "task_ended")
    msg = MultiDOFJointTrajectory()
    msg.header.stamp = Time(seconds=stop).to_msg()
    return msg


def stationary(trace, start_s, end_s):
    """Require independent telemetry at rest across the observation and attempt."""
    if len(trace) < 2 or not np.isfinite(trace).all():
        return False
    yaw = 2 * np.arctan2(trace[:, 7], trace[:, 4])
    return bool(trace[0, 0] <= start_s + .12 and trace[-1, 0] >= end_s - .12
                and np.max(np.diff(trace[:, 0])) <= .12 and np.min(np.diff(trace[:, 0])) >= 0
                and np.abs(trace[:, 2]).max() <= .0004 and np.abs(yaw).max() <= math.radians(.08))


def check_base_trial(plan, trace, moving, task, start_s, end_s):
    """Verify the observed trial condition independently of the task score.

    Args:
        plan: Command record updated by verify, or None before the trigger.
        trace: Measured world-from-base poses with simulation times in seconds.
        moving: Whether the requested condition includes a base disturbance.
        task: Task result and any recorded gripper closure timestamp.
        start_s: First object sample of the trial.
        end_s: Time at which the task process exited.

    Returns:
        Verification and coverage through closure. None means the corresponding
        event was never reached. False means evidence is missing or inconsistent.
    """
    closure = task.get("gripper_closed_ns")
    if not moving:
        return stationary(trace, start_s, end_s), None
    if plan is None:
        late = task.get("stage") in ("grip", "lift", "transfer", "place")
        if closure is not None or task.get("success") or late or not stationary(trace, start_s, end_s):
            return False, False if closure is not None else None
        # Pre-motion perception and planning failures still count toward task outcomes.
        return None, None
    confirmed = plan["confirmed_at_s"] is not None
    if closure is None:
        if task.get("success") or plan["gripper_closed_ns"] is not None or "measured_gap_m" in task:
            return False, None
        return confirmed, None
    covered = bool(confirmed and plan["gripper_closed_ns"] == closure
                   and plan["start_s"] <= closure * 1e-9 <= plan["stop_s"])
    return covered, covered


def schedule(name, shift, base, now):
    """Schedule a single smooth translation or a complete bipolar base cycle."""
    if (shift is None) == (base is None):
        raise ValueError("Specify exactly one motion.")
    # Leave enough time for DDS delivery before the first commanded sample.
    plan = dict(requested_at_s=now, start_s=now + .08, confirmed_at_s=None)
    if shift is not None:
        if not np.isfinite(shift).all() or np.linalg.norm(shift) == 0:
            raise ValueError("Expected a finite nonzero target displacement.")
        return dict(plan, body=name, profile="quintic", duration_s=1., xy_m=list(shift), yaw_deg=0.)
    y, yaw = BASE_PROFILES[base]
    return dict(plan, body="dummy_link", profile="sine_cubed", duration_s=4., xy_m=[0., y], yaw_deg=yaw)


def command(plan):
    """Encode a relative motion for the private MuJoCo evaluation plugin."""
    from geometry_msgs.msg import Transform
    from rclpy.duration import Duration
    from rclpy.time import Time
    from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint

    msg = MultiDOFJointTrajectory(joint_names=[plan["body"]])
    msg.header.frame_id = "world"
    msg.header.stamp = Time(seconds=plan["start_s"]).to_msg()
    offset = Transform()
    offset.translation.x, offset.translation.y = map(float, plan["xy_m"])
    angle = math.radians(plan["yaw_deg"]) / 2
    offset.rotation.z, offset.rotation.w = math.sin(angle), math.cos(angle)
    msg.points = [MultiDOFJointTrajectoryPoint(
        transforms=[offset], time_from_start=Duration(seconds=plan.get("period_s") or plan["duration_s"]).to_msg())]
    return msg


def verify(plan, trace):
    """Check telemetry against the scheduled waveform including its return to rest.

    Args:
        plan: Scheduled command, updated with observed errors and confirmation time.
        trace: World-frame rows of time, XYZ and scalar-first quaternion for the driven body.
    """
    t, duration = plan["start_s"], plan["duration_s"]
    plan["confirmed_at_s"] = None
    rows = trace[(trace[:, 0] >= t - .08) & (trace[:, 0] <= t + duration + .12)]
    plan["sample_count"] = len(rows)
    if len(rows) < 3 or not np.isfinite(rows).all():
        return
    dt = rows[:, 0] - t
    gaps = np.diff(dt)
    if dt[0] > 0 or dt[-1] < duration or gaps.min() < 0 or gaps.max() > .12:
        return
    u = np.clip(dt / duration, 0., 1.)
    base = plan["body"] == "dummy_link"
    scale = np.sin(2 * np.pi * u) ** 3 if base else u**3 * (10 - 15 * u + 6 * u**2)
    if plan["profile"] == "periodic_sine_cubed":
        v = np.clip(rows[:, 0] - plan["stop_s"], 0., 1.)
        fade = 1 - v**3 * (10 - 15 * v + 6 * v**2)
        scale = np.sin(2 * np.pi * np.maximum(dt, 0.) / plan["period_s"])**3 * fade
        if np.abs(scale).max() < .1:
            return
    xy = rows[:, 1:3] - rows[0, 1:3]
    error = np.linalg.norm(xy - scale[:, None] * plan["xy_m"], axis=1)
    plan["max_xy_error_mm"] = float(error.max() * 1e3)
    plan["max_sample_step_mm"] = float(np.linalg.norm(np.diff(xy, axis=0), axis=1).max() * 1e3)
    plan["range_y_mm"] = [float(f(xy[:, 1]) * 1e3) for f in (np.min, np.max)]
    if base:
        yaw = np.rad2deg(2 * np.arctan2(rows[:, 7], rows[:, 4]))
        plan["range_yaw_deg"] = [float(f(yaw)) for f in (np.min, np.max)]
        plan["max_yaw_error_deg"] = float(np.max(np.abs(yaw - scale * plan["yaw_deg"])))
        if plan["profile"] == "periodic_sine_cubed":
            # A zero trace must not pass just because a small excursion fits the absolute tolerance.
            if abs(rows[0, 2]) > .0004:
                return
            if plan["xy_m"][1] and error.max() > .2 * np.abs(scale).max() * plan["xy_m"][1]:
                return
            if plan["yaw_deg"] and plan["max_yaw_error_deg"] > .2 * np.abs(scale).max() * plan["yaw_deg"]:
                return
        if plan["max_yaw_error_deg"] > .08 or error.max() > .0004:
            return
    elif error.max() > min(.002, .1 * np.linalg.norm(plan["xy_m"])):
        return
    plan["confirmed_at_s"] = float(rows[np.searchsorted(dt, duration), 0])


def in_base(world, base):
    """Convert world poses into the moving arm frame for offline tracking diagnostics."""
    t = world[:, 0]
    y = np.interp(t, base[:, 0], base[:, 2])
    yaw = np.interp(t, base[:, 0], 2 * np.arctan2(base[:, 7], base[:, 4]))
    inverse = Rotation.from_euler("z", -yaw)
    xyz = world[:, 1:4].copy()
    xyz[:, 1] -= y
    q = inverse * Rotation.from_quat(world[:, [5, 6, 7, 4]])
    return np.column_stack((t, inverse.apply(xyz), q.as_quat()[:, [3, 0, 1, 2]]))


def response(plan, tracking, trace):
    """Count fresh visual updates actually used before the disturbance ends.

    Args:
        plan: Measured motion record from the evaluation.
        tracking: Task log with image timestamps and issued MPC commands.
        trace: Time-stamped true object poses in the moving arm frame.

    Returns:
        Command counts and relative pose errors for unique, time-aligned observations.
    """
    start = plan["start_s"]
    end = start + plan["duration_s"]
    steps = [item for item in tracking.get("mpc_steps", [])
             if start <= item["stamp_ns"] * 1e-9 <= end]
    used = {item["observation_ns"] for item in steps
            if start <= item["observation_ns"] * 1e-9 <= item["stamp_ns"] * 1e-9}
    stats = dict(commands=len(steps), fresh_images=len(used), aligned_images=0)
    if not used or "seed_stamp_ns" not in tracking:
        return stats
    seed = reference_pose(trace, tracking["seed_stamp_ns"])
    if seed is None:
        return stats
    errors = {}
    for item in tracking.get("samples", []):
        stamp = item["stamp_ns"]
        if stamp not in used or "motion_from_seed" not in item:
            continue
        actual = reference_pose(trace, stamp)
        if actual is not None:
            errors[stamp] = pose_error(np.asarray(item["motion_from_seed"]) @ seed, actual)
    if errors:
        mm, deg = np.median(list(errors.values()), axis=0)
        stats.update(aligned_images=len(errors), median_tracking_mm=float(mm), median_tracking_deg=float(deg))
    return stats


def write_report(directory):
    """Rebuild per-controller results from a comparison directory without running ROS."""
    with (directory / "summary.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    report = {}
    inputs = {}
    profiles = {}
    for row in rows:
        strategy = row["strategy"]
        key = "/".join(row[k] for k in ("route", "scene", "target", "condition"))
        folder = directory / strategy / key
        if not folder.is_dir():
            folder = directory / key
        data = json.loads((folder / "evaluation.json").read_text(encoding="utf-8"))
        group = report.setdefault(strategy, dict(scored=0, lifted=0, success=0, unavailable=0,
                                                 failures=Counter(), trials={}))
        if key in group["trials"]:
            raise ValueError(f"Duplicate motion trial: {strategy}/{key}")
        condition = row["condition"]
        spec = [data[field] for field in ("poses", "query", "camera_model", "placement_xy_m",
                                          "requested_shift_xy_m")]
        if inputs.setdefault(key, spec) != spec:
            raise ValueError(f"Unmatched inputs for {strategy}/{key}")
        actual = data.get("task", {}).get("control_strategy")
        if actual and actual != strategy:
            raise ValueError(f"Expected {strategy} for {key}, got {actual}.")
        plan = data.get("base_motion") or data.get("shift")
        if plan:
            signature = [plan[k] for k in ("profile", "body", "duration_s", "xy_m", "yaw_deg")]
            if profiles.setdefault(key, signature) != signature:
                raise ValueError(f"Unmatched disturbance for {strategy}/{key}")
        trial = dict(outcome=row["outcome"], motion_confirmed=data["motion_confirmed"])
        group["trials"][key] = trial
        if row["status"] == "unavailable":
            group["unavailable"] += 1
            continue
        group["scored"] += 1
        group["lifted"] += int(data["lifted"])
        group["success"] += int(data["success"])
        if not data["success"]:
            group["failures"][row["outcome"]] += 1
        if condition != "static" and data["motion_confirmed"] and plan:
            with np.load(folder / "reference.npz", allow_pickle=False) as ref:
                trial["during_motion"] = response(plan, data["task"].get("tracking", {}), ref[row["target"]])
    if any(group["trials"].keys() != inputs.keys() for group in report.values()):
        raise ValueError("Controllers did not run the same set of motion trials.")
    (directory / "motion_summary.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return report
