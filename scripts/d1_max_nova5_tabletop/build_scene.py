#!/usr/bin/env python3
"""Build a tabletop scene with Nova 5 mounted on a stationary D1 Max."""

import argparse
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import yaml

from scripts.nova5_tabletop.build_scene import SCENE_DIR as TABLETOP_DIR
from scripts.nova5_tabletop.build_scene import add_table, attach_tool
from scripts.nova5_tabletop.build_scene import vector, write_scene


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "sim/scenes/d1_max_nova5/scene.xml"
TOOL_CONFIG = TABLETOP_DIR / "config.yaml"
SCENE_DIR = ROOT / "sim/scenes/visual_grasping/d1_max_nova5_tabletop"
ARM_JOINTS = tuple(f"nova5_joint{index}" for index in range(1, 7))
FEET = tuple(f"{leg}_FOOT_LINK_collision" for leg in ("FAR", "FBL", "RAR", "RBL"))


def foot_clearance(model, data):
    """Return the lowest collision cylinder's distance above the source floor."""
    heights = []
    for name in FEET:
        geom = model.geom(name)
        radius, half_length, _ = geom.size
        axis_z = float(data.geom(name).xmat.reshape(3, 3)[2, 2])
        support = radius * np.sqrt(max(0, 1 - axis_z**2)) + half_length * abs(axis_z)
        heights.append(data.geom(name).xpos[2] - support)
    return min(heights)


def freeze_d1(root, model, data):
    """Bake the standing pose into rigid transforms and remove dog actuation.

    Args:
        root: Combined scene XML to modify.
        model: Compiled combined scene with all original joints.
        data: Source state forwarded at its standing keyframe.
    """
    base = root.find("worldbody/body[@name='BASE_LINK']")
    clearance = foot_clearance(model, data)
    for element in base.iter("body"):
        joints = element.findall("joint")
        if not joints or joints[0].get("name") in ARM_JOINTS:
            continue
        body_id = model.body(element.get("name")).id
        parent_id = model.body_parentid[body_id]
        parent_rotation = data.xmat[parent_id].reshape(3, 3)
        position = parent_rotation.T @ (data.xpos[body_id] - data.xpos[parent_id])
        rotation = parent_rotation.T @ data.xmat[body_id].reshape(3, 3)
        quaternion = np.empty(4)
        mujoco.mju_mat2Quat(quaternion, rotation.ravel())
        if element is base:
            position[2] -= clearance
        element.set("pos", vector(position))
        element.set("quat", vector(quaternion))
        for joint in joints:
            element.remove(joint)

    actuators = root.find("actuator")
    for actuator in list(actuators):
        if actuator.get("joint") not in ARM_JOINTS:
            actuators.remove(actuator)


def build_scene(config, tool, destination):
    """Add the workbench and arm tools to the frozen combination scene."""
    source_model = mujoco.MjModel.from_xml_path(str(SOURCE))
    standing = mujoco.MjData(source_model)
    mujoco.mj_resetDataKeyframe(source_model, standing, source_model.key("home").id)
    mujoco.mj_forward(source_model, standing)

    root = ET.parse(SOURCE).getroot()
    root.set("model", "d1_max_nova5_tabletop")
    freeze_d1(root, source_model, standing)
    root.remove(root.find("keyframe"))
    root.find("size").attrib.pop("nkey", None)
    for mesh in root.findall("asset/mesh"):
        original = SOURCE.parent / mesh.get("file")
        mesh.set("file", Path(os.path.relpath(original, destination.parent)).as_posix())

    world = root.find("worldbody")
    world.remove(world.find("geom[@name='ground']"))
    world.remove(world.find("light"))
    add_table(world, config, floor_z=0.0)
    flange = world.find(".//body[@name='nova5_Link6']")
    profile = attach_tool(root, flange, tool, destination)
    # Match the tabletop arm's ideal gravity compensation for position control.
    for body in world.find(".//body[@name='nova5_Link1']").iter("body"):
        body.set("gravcomp", "1")

    statistic = root.find("statistic")
    statistic.set("center", "0.35 0 0.65")
    statistic.set("extent", "1.32")
    visual = root.find("visual")
    visual.find("global").set("azimuth", "-125")
    visual.find("global").set("elevation", "-24")
    ET.SubElement(visual, "map", znear="0.005")
    write_scene(root, destination, config["arm_poses"][profile], ARM_JOINTS)


def main():
    """Generate the scene using the existing robot combination and wrist tools."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    if not SOURCE.is_file():
        parser.error("Build the combined robot with python scripts/d1_max_nova5/build_scene.py.")
    scene = SCENE_DIR / "scene.xml"
    try:
        config = yaml.safe_load((SCENE_DIR / "config.yaml").read_text(encoding="utf-8"))
        tool = yaml.safe_load(TOOL_CONFIG.read_text(encoding="utf-8"))
        build_scene(config, tool, scene)
    except (OSError, ValueError, KeyError) as error:
        parser.exit(1, f"D1 Max tabletop scene build failed. {error}\n")
    print(f"Built {scene.relative_to(ROOT)}.")


if __name__ == "__main__":
    main()
