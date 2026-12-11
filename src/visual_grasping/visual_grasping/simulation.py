"""Derive the ROS tool model from the geometry used by MuJoCo."""

import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


def numbers(element, attribute, default):
    """Read a space-delimited MJCF vector, with a default for omitted values."""
    return np.fromstring(element.get(attribute, default), sep=" ")


def vector(values):
    """Format a metric vector for URDF."""
    return " ".join(f"{value:.12g}" for value in values)


def add_link(robot, name, parent, xyz, *, rpy=(0, 0, 0), mjcf=None, joint_name=None):
    """Add a fixed or prismatic tool link and its MJCF box geometry."""
    link = ET.SubElement(robot, "link", name=name)
    joint = ET.SubElement(robot, "joint", name=joint_name or f"{name}_fixed",
                          type="prismatic" if joint_name else "fixed")
    ET.SubElement(joint, "parent", link=parent)
    ET.SubElement(joint, "child", link=name)
    ET.SubElement(joint, "origin", xyz=vector(xyz), rpy=vector(rpy))
    if mjcf is None:
        return joint
    for geom in mjcf.findall("geom"):
        if geom.get("type") != "box":
            raise ValueError(f"Expected a box for tool geometry {geom.get('name')}.")
        for kind in ("visual", "collision"):
            element = ET.SubElement(link, kind)
            ET.SubElement(element, "origin", xyz=geom.get("pos", "0 0 0"))
            geometry = ET.SubElement(element, "geometry")
            ET.SubElement(geometry, "box", size=vector(2 * numbers(geom, "size", "")))
    return joint


def extensions(scene):
    """Return URDF and SRDF fragments for the tabletop gripper and wrist camera.

    Args:
        scene: Generated MJCF scene with a tool on the Link6 flange.
    """
    flange = scene.find(".//body[@name='Link6']")
    mount = flange.find("body[@name='gripper_mount']")
    camera_mount = flange.find("body[@name='wrist_camera_mount']")
    robot = ET.Element("robot")
    add_link(robot, "gripper_mount", "Link6", numbers(mount, "pos", "0 0 0"), mjcf=mount)
    tcp = mount.find("site[@name='gripper_tcp']")
    add_link(robot, "gripper_tcp", "gripper_mount", numbers(tcp, "pos", "0 0 0"))
    for side in ("left", "right"):
        body = mount.find(f"body[@name='{side}_finger']")
        mjcf_joint = body.find("joint")
        joint = add_link(robot, body.get("name"), "gripper_mount",
                         numbers(body, "pos", "0 0 0"), mjcf=body,
                         joint_name=mjcf_joint.get("name"))
        ET.SubElement(joint, "axis", xyz=mjcf_joint.get("axis"))
        lower, upper = mjcf_joint.get("range").split()
        ET.SubElement(joint, "limit", lower=lower, upper=upper, effort="28", velocity="0.1")
        if side == "right":
            ET.SubElement(joint, "mimic", joint="left_finger_joint")

    add_link(robot, "wrist_camera_mount", "Link6", (0, 0, 0), mjcf=camera_mount)
    camera = camera_mount.find("camera")
    right, up = numbers(camera, "xyaxes", "").reshape((2, 3))
    # MJCF camera looks down -Z while ROS optical coordinates look along +Z.
    optical = np.column_stack((right, -up, np.cross(up, right)))
    rpy = Rotation.from_matrix(optical).as_euler("xyz")
    add_link(robot, "wrist_camera_optical_frame", "wrist_camera_mount",
             numbers(camera, "pos", "0 0 0"), rpy=rpy)

    hardware = ET.SubElement(robot, "ros2_control")
    driven = ET.SubElement(hardware, "joint", name="left_finger_joint")
    ET.SubElement(driven, "command_interface", name="position")
    ET.SubElement(driven, "state_interface", name="position")
    ET.SubElement(driven, "state_interface", name="velocity")

    semantics = ET.Element("robot")
    for first, second in (
        ("Link6", "gripper_mount"), ("Link6", "wrist_camera_mount"),
        ("gripper_mount", "wrist_camera_mount"),
        ("gripper_mount", "left_finger"), ("gripper_mount", "right_finger"),
    ):
        ET.SubElement(semantics, "disable_collisions", link1=first, link2=second,
                      reason="Tool assembly")
    return ET.tostring(robot, encoding="unicode"), ET.tostring(semantics, encoding="unicode")


def tool_dimensions(scene):
    """Read the TCP, jaw footprint, and opening limits from the simulated gripper."""
    mount = scene.find(".//body[@name='gripper_mount']")
    finger = mount.find("body[@name='left_finger']")
    half = numbers(finger.find("geom"), "size", "")
    finger_center = numbers(finger, "pos", "0 0 0")
    tcp = numbers(mount.find("site[@name='gripper_tcp']"), "pos", "0 0 0")
    opening = 2.0 * (finger_center[0] - half[0])
    travel = numbers(finger.find("joint"), "range", "")[1]
    return {
        "flange_to_tcp_m": numbers(mount, "pos", "0 0 0") + tcp,
        "mount_tcp_m": tcp,
        "max_gap_m": opening,
        "min_gap_m": opening - 2.0 * travel,
        "finger_sweep_center_m": np.array([0.0, finger_center[1], finger_center[2]]),
        "finger_depth_m": 2.0 * half[2],
        "finger_span_m": 2.0 * half[1],
        "finger_width_m": 2.0 * half[0],
    }
