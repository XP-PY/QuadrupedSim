"""Derive the ROS tool model from the geometry used by MuJoCo."""

from itertools import combinations
import xml.etree.ElementTree as ET

import numpy as np
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import SwitchController
from mujoco_ros2_control_msgs.msg import SimulationState
from mujoco_ros2_control_msgs.srv import ResetWorld
from scipy.spatial.transform import Rotation

from visual_grasping.configuration import TABLETOP_DIR
from visual_grasping.planning_execution.ros_calls import service
from visual_grasping.tool_geometry import numbers, tool_dimensions


def vector(values):
    """Format a metric vector for URDF."""
    return " ".join(f"{value:.12g}" for value in values)


def add_geometry(link, geom, meshes):
    """Use the same visual meshes and contact boxes in MoveIt as in MuJoCo."""
    kind = geom.get("type")
    if kind == "mesh":
        roles = ("visual",)
    elif kind == "box":
        roles = ("collision",) if geom.get("group") == "3" else ("visual", "collision")
    else:
        raise ValueError(f"Unsupported tool geometry: {kind}")
    for role in roles:
        item = ET.SubElement(link, role)
        rotation = Rotation.from_euler("XYZ", numbers(geom, "euler", "0 0 0"))
        ET.SubElement(item, "origin", xyz=geom.get("pos", "0 0 0"),
                      rpy=vector(rotation.as_euler("xyz")))
        shape = ET.SubElement(item, "geometry")
        if kind == "box":
            ET.SubElement(shape, "box", size=vector(2 * numbers(geom, "size", "")))
        else:
            ET.SubElement(shape, "mesh", filename=meshes[geom.get("mesh")])
        if role == "visual" and geom.get("rgba"):
            material = ET.SubElement(item, "material", name=geom.get("name") + "_material")
            ET.SubElement(material, "color", rgba=geom.get("rgba"))


def add_link(robot, name, parent, xyz, *, rpy=(0, 0, 0), joint=None):
    """Attach a named tool frame and return the URDF link and incoming joint."""
    link = ET.SubElement(robot, "link", name=name)
    kind = "fixed" if joint is None else {"slide": "prismatic", "hinge": "revolute"}[joint.get("type")]
    incoming = ET.SubElement(robot, "joint", name=name + "_fixed" if joint is None else joint.get("name"),
                             type=kind)
    ET.SubElement(incoming, "parent", link=parent)
    ET.SubElement(incoming, "child", link=name)
    ET.SubElement(incoming, "origin", xyz=vector(xyz), rpy=vector(rpy))
    return link, incoming


def extensions(scene, directory=TABLETOP_DIR):
    """Build URDF, mimic relationships and SRDF from the assembled tool tree.

    Args:
        scene: Generated MJCF root with the tool mounted on Link6.
        directory: Directory containing the XML, used to resolve local mesh paths.
    """
    flange = scene.find(".//body[@name='Link6']")
    mount = flange.find("body[@name='gripper_mount']")
    camera_mount = flange.find("body[@name='wrist_camera_mount']")
    robot = ET.Element("robot")
    meshes = {obj.get("name"): (directory / obj.get("file")).resolve().as_uri()
              for obj in scene.findall("asset/mesh") if obj.get("file")}
    relations = {row.get("joint1"): numbers(row, "polycoef", "0 1 0 0 0")
                 for row in scene.findall("equality/joint")}
    actuator = scene.find("actuator/position[@name='gripper_close']")
    master = actuator.get("joint")
    # The original fixture writes left = right, while the STEP tool writes
    # each follower as a polynomial in the driven joint.
    for row in scene.findall("equality/joint"):
        if row.get("joint1") == master and np.array_equal(
                relations[master], [0, 1, 0, 0, 0]):
            relations[row.get("joint2")] = relations[master]
    travel = numbers(actuator, "ctrlrange", "")[1]
    effort = actuator.get("forcerange").split()[1]

    def attach(body, parent):
        """Copy one MJCF link and descend into its parallel linkage branches."""
        name = body.get("name")
        joint = body.find("joint")
        # The sensor installation rotates its whole body, including the optical frame.
        rotation = Rotation.from_euler("XYZ", numbers(body, "euler", "0 0 0"))
        link, incoming = add_link(robot, name, parent, numbers(body, "pos", "0 0 0"),
                                  rpy=rotation.as_euler("xyz"), joint=joint)
        for geom in body.findall("geom"):
            add_geometry(link, geom, meshes)
        if joint is not None:
            ET.SubElement(incoming, "axis", xyz=joint.get("axis"))
            scale = 1.0
            if joint.get("name") != master:
                # URDF supports only linear mimic. The jaw carrier and counter
                # rotation are exact. Fit outer cosmetic links at both limits.
                poly = relations[joint.get("name")]
                scale = float(np.polynomial.polynomial.polyval(travel, poly) / travel)
                ET.SubElement(incoming, "mimic", joint=master, multiplier=str(scale))
            ET.SubElement(incoming, "limit", lower="0", upper=str(scale * travel),
                          effort=effort, velocity="1.0" if joint.get("type") == "hinge" else "0.1")
        for child in body.findall("body"):
            attach(child, name)

    attach(mount, "Link6")
    attach(camera_mount, "Link6")
    tcp = mount.find("site[@name='gripper_tcp']")
    add_link(robot, "gripper_tcp", "gripper_mount", numbers(tcp, "pos", "0 0 0"))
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
    # The linked proxies overlap at their pins. Keep arm and environment
    # collisions enabled while matching the tool's internal MJCF contact mask.
    links = [body.get("name") for body in mount.iter("body")] + ["wrist_camera_mount"]
    pairs = [("Link6", "gripper_mount"), ("Link6", "wrist_camera_mount")]
    for first, second in [*pairs, *combinations(links, 2)]:
        ET.SubElement(semantics, "disable_collisions", link1=first, link2=second,
                      reason="Tool assembly")
    return ET.tostring(robot, encoding="unicode"), ET.tostring(semantics, encoding="unicode")


class WorldReset:
    """Reset the simulated arm and objects without replaying stale controller commands."""

    def __init__(self, node):
        """Create simulator and controller service clients on a standalone task node."""
        self.node = node
        self.reset = node.create_client(ResetWorld, "/mujoco_ros2_control_node/reset_world")
        self.switch = node.create_client(SwitchController, "/controller_manager/switch_controller")

    def controllers(self, active):
        """Switch the motion controllers so their previous command cannot survive a reset."""
        names = ["nova5_group_controller", "gripper_controller"]
        result = service(self.node, self.switch, SwitchController.Request(
            activate_controllers=names if active else [],
            deactivate_controllers=[] if active else names,
            strictness=SwitchController.Request.STRICT, timeout=Duration(sec=3),
        ))
        if not result.ok:
            raise RuntimeError("The simulator could not switch the motion controllers for reset.")

    def observe(self, bodies=()):
        """Restore the observation keyframe, optionally overriding free-body poses.

        Call only between actions. Both controllers are reactivated even when
        the simulator rejects a pose override.
        """
        self.controllers(False)
        try:
            response = service(self.node, self.reset, ResetWorld.Request(
                keyframe="observe", state_overrides=SimulationState(free_joints=list(bodies))
            ))
        finally:
            self.controllers(True)
        if not response.success:
            raise RuntimeError(f"Scene reset failed: {response.message}.")
