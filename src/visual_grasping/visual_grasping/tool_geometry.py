"""Read the same metric parallel-gripper geometry with and without ROS."""

from hashlib import sha256
import json
import math
from pathlib import Path

import numpy as np


def numbers(element, attribute, default):
    """Read a space-delimited MJCF vector, with a default for omitted values."""
    return np.fromstring(element.get(attribute, default), sep=" ")


def tool_dimensions(scene):
    """Read the TCP, jaw footprint, and opening limits from the simulated gripper."""
    mount = scene.find(".//body[@name='gripper_mount']")
    palm = mount.find("geom[@name='gripper_palm']")
    finger = mount.find(".//body[@name='left_finger']")
    pad = finger.find("geom[@name='left_pad']")
    half = numbers(pad, "size", "")
    finger_center = numbers(finger, "pos", "0 0 0") + numbers(pad, "pos", "0 0 0")
    tcp = numbers(mount.find("site[@name='gripper_tcp']"), "pos", "0 0 0")
    joint = mount.find(".//joint[@name='left_finger_joint']")
    travel = numbers(joint, "range", "")[1]
    linkage = {}
    if joint.get("type") == "hinge":
        carrier = mount.find("body[@name='left_carrier']")
        pivot = numbers(carrier, "pos", "")
        arm = numbers(finger, "pos", "")
        radius = math.hypot(arm[0], arm[2])
        linkage = {"link_radius_m": radius, "open_angle_rad": math.atan2(arm[0], arm[2])}
        finger_center += pivot
        # Use the longest reach during closure for support-plane checks.
        finger_center[2] += radius - arm[2]
    opening = round(2.0 * (finger_center[0] - half[0]), 9)
    minimum = gap_for_position(dict(max_gap_m=opening, **linkage), travel)
    return {
        "flange_to_tcp_m": numbers(mount, "pos", "0 0 0") + tcp,
        "palm_center_m": numbers(palm, "pos", "0 0 0"),
        "palm_size_m": 2 * numbers(palm, "size", ""),
        "mount_tcp_m": tcp,
        "max_gap_m": opening,
        "min_gap_m": max(0.0, round(minimum, 9)),
        **linkage,
        "finger_sweep_center_m": np.array([0.0, finger_center[1], finger_center[2]]),
        "finger_depth_m": 2.0 * half[2],
        "finger_span_m": 2.0 * half[1],
        "finger_width_m": 2.0 * half[0],
    }


def gripper_id(tool):
    """Identify the tool geometry so presets cannot silently use a different TCP."""
    values = {key: np.round(value, 9).tolist() for key, value in tool.items()}
    digest = sha256(json.dumps(values, sort_keys=True).encode()).hexdigest()
    return "parallel_" + digest[:16]


def position_for_gap(tool, gap):
    """Convert the inner gap in meters to a closing angle or a linear stroke."""
    displacement = (tool["max_gap_m"] - gap) / 2
    radius = tool.get("link_radius_m", 0)
    if not radius:
        return displacement
    angle = tool["open_angle_rad"]
    return angle - math.asin(math.sin(angle) - displacement / radius)


def gap_for_position(tool, position):
    """Report the distance between the two parallel pads in meters."""
    radius = tool.get("link_radius_m", 0)
    if not radius:
        return tool["max_gap_m"] - 2 * position
    angle = tool["open_angle_rad"]
    return tool["max_gap_m"] - 2 * radius * (math.sin(angle) - math.sin(angle - position))


def library_directory(directory, tool):
    """Isolate reviewed CAD-tool grasps from legacy fixture selections."""
    base = Path(directory)
    return base / "ctag2f120d" if tool.get("link_radius_m") else base


def pad_center(tool, gap):
    """Locate a parallel pad's axial center at a specified metric gap.

    The nominal sweep center is the longest reach during closing. On the
    four-bar mechanism the fingers retract as the carriers pivot outward.
    """
    center = tool["finger_sweep_center_m"].copy()
    if tool.get("link_radius_m"):
        theta = tool["open_angle_rad"] - position_for_gap(tool, gap)
        center[2] -= tool["link_radius_m"] * (1.0 - math.cos(theta))
    return center
