#!/usr/bin/env python3
"""Generate a textured wrist-tracking scene from the Point2Pose YCB assets."""

import os
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

SCENE_DIR = Path("sim/scenes/visual_grasping/nova5_tabletop")


def vector(values):
    """Format local MJCF vectors in SI units."""
    return " ".join(f"{x:.12g}" for x in values)


def replace_target(root, assets, original, name, source, scale):
    """Center the scaled visual mesh on a simple contact box in the free-body frame."""
    body = root.find(f"worldbody/body[@name='{original}']")
    obj = assets / source / "textured_mesh.obj"
    vertices = np.array([line.split()[1:4] for line in obj.read_text().splitlines()
                         if line.startswith("v ")], dtype=float) * scale
    center = (vertices.min(axis=0) + vertices.max(axis=0)) / 2
    half = np.ptp(vertices, axis=0) / 2
    body.set("name", name)
    body.find("freejoint").set("name", name + "_free")
    pos = np.fromstring(body.attrib["pos"], sep=" ")
    pos[2] = half[2] + 0.001
    body.set("pos", vector(pos))
    for geom in body.findall("geom"):
        body.remove(geom)
    # The hidden box provides approximate tabletop and gripper contacts.
    # The visual mesh is used for rendering only.
    ET.SubElement(body, "geom", type="box", size=vector(half), mass="0.045",
                  rgba="0 0 0 0", group="3")
    asset = root.find("asset")
    local = Path(os.path.relpath(obj, SCENE_DIR))
    ET.SubElement(asset, "mesh", name=name, file=str(local), scale=vector([scale] * 3))
    ET.SubElement(asset, "texture", name=name, type="2d", file=str(local.with_name("material_0.png")))
    ET.SubElement(asset, "material", name=name, texture=name, specular="0.15")
    ET.SubElement(body, "geom", name=name + "_visual", type="mesh", mesh=name, material=name,
                  pos=vector(-center), contype="0", conaffinity="0", mass="0")
    return pos


def main():
    """Keep the stock camera and robot while changing the two visual targets."""
    workspace = Path(os.environ.get("SHARED_ROOT", Path.cwd().parent))
    runtime = Path(os.environ.get("TRACKING_RUNTIME_DIR", workspace / ".cache/quadrupedsim/tracking"))
    assets = runtime.resolve() / "point-to-pose/assets"
    scene = ET.parse(SCENE_DIR / "multi_object.xml")
    root = scene.getroot()
    food = replace_target(root, assets, "cube", "meat_can", "ycb_010_potted_meat_can", 0.48)
    sauce = replace_target(root, assets, "bottle", "mustard", "ycb_006_mustard_bottle", 0.35)
    for key in root.findall("keyframe/key"):
        q = np.fromstring(key.attrib["qpos"], sep=" ")
        q[-14:-11], q[-7:-4] = food, sauce
        key.set("qpos", vector(q))
    output = SCENE_DIR / "tracking_ycb.xml"
    ET.indent(scene)
    scene.write(output, encoding="utf-8", xml_declaration=True)
    mujoco.MjModel.from_xml_path(str(output))
    print(f"Validated {output}")


if __name__ == "__main__":
    main()
