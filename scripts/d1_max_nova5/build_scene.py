#!/usr/bin/env python3
"""Attach the Nova 5 to the floating D1 Max base and build a combined MJCF."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[2]
DOG_DIR = ROOT / "sim/robots/d1_max"
ARM_DIR = ROOT / "sim/robots/dobot_nova5"
SCENE_DIR = ROOT / "sim/scenes/d1_max_nova5"
ARM_PREFIX = "nova5_"
SOURCE_FILES = (DOG_DIR / "scene.xml", DOG_DIR / "robot.xml", ARM_DIR / "robot.xml")


def model_inputs():
    """Return the relative names and SHA-256 digests of the component XML files."""
    commands = (
        "python scripts/d1_max/build_d1_model.py",
        "python scripts/d1_max/build_d1_model.py",
        "python scripts/dobot_nova5/build_nova5_model.py",
    )
    inputs = {}
    for path, command in zip(SOURCE_FILES, commands, strict=True):
        if not path.is_file():
            raise FileNotFoundError(f"Missing component model at {path}. Run {command} first.")
        inputs[path.relative_to(ROOT).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
    return inputs


def numbers(values):
    """Format joint states and controls as space-separated MJCF attributes."""
    return " ".join(f"{value:.15g}" for value in values)


def replace_keyframes(root, model, arm_pose):
    """Combine the D1 home and drop keyframes with the selected arm pose."""
    arm_home = model.key(f"{ARM_PREFIX}{arm_pose}")
    arm_qpos = [model.joint(f"{ARM_PREFIX}joint{i}").qposadr[0] for i in range(1, 7)]
    arm_ctrl = [model.actuator(f"{ARM_PREFIX}joint{i}_position").id for i in range(1, 7)]
    root.remove(root.find("keyframe"))
    keyframes = ET.SubElement(root, "keyframe")
    for name in ("home", "drop"):
        dog_home = model.key(name)
        qpos, ctrl = dog_home.qpos.copy(), dog_home.ctrl.copy()
        qpos[arm_qpos] = arm_home.qpos[arm_qpos]
        ctrl[arm_ctrl] = arm_home.ctrl[arm_ctrl]
        ET.SubElement(keyframes, "key", name=name, qpos=numbers(qpos), ctrl=numbers(ctrl))


def mount_surfaces(model, data):
    """Measure the roof under the arm footprint and the bottom of the arm base.

    Args:
        model: Combined MuJoCo model with both visual meshes.
        data: Forwarded state with current body and geom transforms.

    Returns:
        Roof and arm underside heights in meters in the D1 Max base frame.

    Raises:
        ValueError: If the arm footprint has no D1 Max body surface under it.
    """
    base = data.body("BASE_LINK")
    basis = base.xmat.reshape(3, 3)
    arm_geom = model.geom("nova5_base_link_visual").id
    mesh_id = model.geom_dataid[arm_geom]
    start = model.mesh_vertadr[mesh_id]
    vertices = model.mesh_vert[start:start + model.mesh_vertnum[mesh_id]]
    world = vertices @ data.geom_xmat[arm_geom].reshape(3, 3).T + data.geom_xpos[arm_geom]
    local = (world - base.xpos) @ basis
    bottom = float(local[:, 2].min())
    footprint = local[local[:, 2] <= bottom + 0.001, :2]

    # Sample the center and eight perimeter points of the mounting face.
    angles = np.arange(8) * math.pi / 4
    directions = np.column_stack((np.cos(angles), np.sin(angles)))
    perimeter = footprint[np.argmax(footprint @ directions.T, axis=0)]
    samples = np.vstack((footprint.mean(axis=0), perimeter))
    roof_geom = model.geom("BASE_LINK_visual").id
    roof_center_z = (data.geom_xpos[roof_geom] - base.xpos) @ basis[:, 2]
    ray_z = roof_center_z + model.geom_rbound[roof_geom] + 0.05
    heights = []
    for x, y in samples:
        origin = base.xpos + basis @ np.array([x, y, ray_z])
        distance = mujoco.mj_rayMesh(model, data, roof_geom, origin, -basis[:, 2])
        if distance >= 0:
            heights.append(float(ray_z - distance))
    if not heights:
        raise ValueError("No D1 Max body surface was found below the Nova 5 base.")
    return max(heights), bottom


def build_scene(config, stage):
    """Compose the robot bodies and write a relocatable scene file.

    Args:
        config: Mount position, yaw, and initial arm pose.
        stage: Temporary directory used to prepare the scene.

    Returns:
        Metadata describing the mount, the source masses, and scene dimensions.
    """
    dog = mujoco.MjSpec.from_file(str(DOG_DIR / "scene.xml"))
    arm = mujoco.MjSpec.from_file(str(ARM_DIR / "robot.xml"))
    mount = config["mount"]
    roof = dog.geom("BASE_LINK_collision")
    position = [*mount["xy_m"], float(roof.pos[2] + roof.size[2])]
    yaw = math.radians(mount["yaw_deg"])
    orientation = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]

    # Joint-free mounting keeps the arm mass and gravity in the floating base dynamics.
    base = dog.body("BASE_LINK")
    frame = base.add_frame(name="nova5_mount", pos=position, quat=orientation)
    for body in arm.bodies:
        body.gravcomp = 0
    dog.attach(arm, prefix=ARM_PREFIX, frame=frame)
    dog.modelname = "d1_max_nova5"
    dog.stat.center[:] = [0.0, 0.0, 0.85]
    dog.stat.extent = 1.6
    model = dog.compile()
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    roof_height, arm_bottom = mount_surfaces(model, data)
    vertical_shift = roof_height + mount["above_roof_m"] - arm_bottom
    position[2] += vertical_shift

    robot = ET.fromstring(dog.to_xml())
    # The compiled attachment serializes its frame transform on the arm root.
    arm_root = robot.find(f".//body[@name='{ARM_PREFIX}dummy_link']")
    arm_root_pos = np.fromstring(arm_root.attrib.get("pos", "0 0 0"), sep=" ")
    arm_root_pos[2] = position[2]
    arm_root.set("pos", numbers(arm_root_pos))
    robot.find("compiler").attrib.pop("meshdir", None)
    for mesh in robot.findall("asset/mesh"):
        component = ARM_DIR if mesh.attrib["name"].startswith(ARM_PREFIX) else DOG_DIR
        path = component / "meshes" / Path(mesh.attrib["file"]).name
        if not path.is_file():
            raise FileNotFoundError(f"Missing component mesh at {path}. Rebuild the component first.")
        mesh.set("file", Path(os.path.relpath(path, SCENE_DIR)).as_posix())
    replace_keyframes(robot, model, config["arm_pose"])
    ET.indent(robot, space="  ")
    ET.ElementTree(robot).write(stage / "scene.xml", encoding="utf-8", xml_declaration=True)

    arm_mass = sum(
        float(model.body(index).mass[0]) for index in range(model.nbody)
        if model.body(index).name.startswith(ARM_PREFIX)
    )
    total_mass = float(model.body_mass.sum())
    return {
        "mujoco_version": mujoco.__version__,
        "mount_position_base_m": position,
        "mount_quaternion_wxyz": orientation,
        "mount_roof_surface_base_m": roof_height,
        "mount_clearance_m": mount["above_roof_m"],
        "arm_pose": config["arm_pose"],
        "masses_kg": {"d1_max": total_mass - arm_mass, "dobot_nova5": arm_mass, "combined": total_mass},
        "nq": model.nq,
        "nv": model.nv,
        "nu": model.nu,
    }


def main():
    """Build the combined scene from the two existing robot descriptions."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    try:
        inputs = model_inputs()
        config_data = (SCENE_DIR / "config.yaml").read_bytes()
        with TemporaryDirectory(prefix=".build-", dir=SCENE_DIR) as directory:
            stage = Path(directory)
            manifest = build_scene(yaml.safe_load(config_data), stage)
            manifest["component_sha256"] = inputs
            manifest["config_sha256"] = hashlib.sha256(config_data).hexdigest()
            manifest["scene_sha256"] = hashlib.sha256((stage / "scene.xml").read_bytes()).hexdigest()
            (stage / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
            (stage / "scene.xml").replace(SCENE_DIR / "scene.xml")
            (stage / "manifest.json").replace(SCENE_DIR / "manifest.json")
    except (OSError, ValueError, KeyError) as error:
        parser.exit(1, f"Combined scene build failed. {error}\n")
    print(f"Built {SCENE_DIR / 'scene.xml'} with {manifest['nu']} actuators and mass {manifest['masses_kg']['combined']:.4f} kg.")


if __name__ == "__main__":
    main()
