#!/usr/bin/env python3
"""Build a fixed-base Dobot Nova 5 robot and floor scene in MJCF."""

import argparse
import hashlib
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import mujoco
import yaml

if __package__:
    from .download_description import MESH_DIR, REPOSITORY, REVISION, ROOT, SOURCE_HASHES, URDF_FILE, require_description
else:
    from download_description import MESH_DIR, REPOSITORY, REVISION, ROOT, SOURCE_HASHES, URDF_FILE, require_description


ROBOT_DIR = ROOT / "sim/robots/dobot_nova5"
JOINT_NAMES = tuple(f"joint{i}" for i in range(1, 7))
EE_SITE = "link6_reference"


def vector(values):
    """Format a sequence of numbers for an MJCF attribute."""
    return " ".join(str(value) for value in values)


def import_urdf(cache, staging):
    """Import the verified URDF and return its canonical MJCF tree.

    Args:
        cache: Directory containing the verified upstream files.
        staging: Temporary output directory used for import and mesh copying.

    Returns:
        The source URDF and imported MJCF root elements.
    """
    source = ET.parse(cache / URDF_FILE).getroot()
    prepared = ET.fromstring(ET.tostring(source))
    for link in prepared.findall("link"):
        for kind in ("visual", "collision"):
            geom = link.find(kind)
            if geom is not None:
                geom.set("name", f"{link.attrib['name']}_{kind}")
                mesh = geom.find("geometry/mesh")
                mesh.set("filename", Path(mesh.attrib["filename"]).name)
    mesh_dir = staging / "meshes"
    mesh_dir.mkdir()
    for name in SOURCE_HASHES:
        if name.startswith(f"{MESH_DIR}/") or name == "LICENSE":
            shutil.copy2(cache / name, mesh_dir)
    extension = ET.SubElement(prepared, "mujoco")
    ET.SubElement(
        extension, "compiler", meshdir=str(mesh_dir), discardvisual="false",
        fusestatic="false", inertiafromgeom="false",
    )
    urdf_path = staging / "prepared.urdf"
    ET.ElementTree(prepared).write(urdf_path, encoding="utf-8")
    imported = mujoco.MjModel.from_xml_path(str(urdf_path))
    imported_path = staging / "imported.xml"
    mujoco.mj_saveLastXML(str(imported_path), imported)
    return source, ET.parse(imported_path).getroot()


def preserve_inertias(source, robot):
    """Restore the original link masses, centers of mass, and inertia tensors."""
    for link in source.findall("link[inertial]"):
        original = link.find("inertial")
        origin = original.find("origin")
        if any(float(angle) for angle in origin.attrib.get("rpy", "0 0 0").split()):
            raise ValueError("Inertia conversion requires an aligned URDF inertial frame.")
        body = robot.find(f".//body[@name='{link.attrib['name']}']")
        inertial = body.find("inertial")
        tensor = original.find("inertia").attrib
        inertial.attrib.clear()
        inertial.attrib.update(
            pos=origin.attrib["xyz"],
            mass=original.find("mass").attrib["value"],
            fullinertia=vector(tensor[key] for key in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")),
        )


def add_position_control(source, robot, config):
    """Add six position actuators and keyframes in the source joint order.

    Args:
        source: URDF root supplying joint limits and link names.
        robot: MJCF root updated in place.
        config: Simulation gains, torque limits, and named joint positions.
    """
    actuator = ET.SubElement(robot, "actuator")
    control = config["position_control"]
    for index, name in enumerate(JOINT_NAMES):
        original = source.find(f"joint[@name='{name}']")
        joint = robot.find(f".//joint[@name='{name}']")
        limit = original.find("limit").attrib
        joint.set("armature", str(control["armature"][index]))
        child = original.find("child").attrib["link"]
        robot.find(f".//body[@name='{child}']").set("gravcomp", str(control["gravity_compensation"]))
        torque = control["torque_limit_nm"][index]
        ET.SubElement(
            actuator, "position", name=f"{name}_position", joint=name,
            kp=str(control["kp"][index]), kv=str(control["kv"][index]),
            ctrllimited="true", ctrlrange=vector((limit["lower"], limit["upper"])),
            forcelimited="true", forcerange=vector((-torque, torque)),
        )
    keyframes = ET.SubElement(robot, "keyframe")
    for name, values in config["poses"].items():
        pose = vector(values)
        ET.SubElement(keyframes, "key", name=name, qpos=pose, ctrl=pose)


def make_scene():
    """Create the default scene with a fixed arm, a floor, and a work light."""
    scene = ET.Element("mujoco", model="dobot_nova5_scene")
    ET.SubElement(scene, "include", file="robot.xml")
    ET.SubElement(scene, "statistic", center="0 0 0.55", extent="1.25")
    visual = ET.SubElement(scene, "visual")
    ET.SubElement(visual, "global", azimuth="135", elevation="-18", offwidth="800", offheight="600")
    world = ET.SubElement(scene, "worldbody")
    ET.SubElement(world, "light", pos="0 -1 2.2", dir="0 0 -1", directional="true")
    ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 0.10", rgba="0.26 0.29 0.32 1")
    return scene


def write_xml(root, path):
    """Write an indented MJCF document using UTF-8."""
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


def build_description(cache, output_dir, config_path):
    """Compile and publish a Nova 5 scene from the verified source.

    Args:
        cache: Directory containing the verified upstream files.
        output_dir: Destination for the generated MJCF files and meshes.
        config_path: YAML file with the simulation parameters.

    Returns:
        Build metadata with source identifiers, model dimensions, and hashes.
    """
    config_data = config_path.read_bytes()
    config = yaml.safe_load(config_data)
    output_dir.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".nova5-build-", dir=output_dir) as directory:
        staging = Path(directory)
        source, robot = import_urdf(cache, staging)
        robot.set("model", "dobot_nova5")
        compiler = robot.find("compiler")
        compiler.attrib.update(meshdir="meshes", fusestatic="false", inertiafromgeom="false")
        for mesh in robot.findall("asset/mesh"):
            mesh.set("file", Path(mesh.attrib["file"]).name)
        option = ET.SubElement(robot, "option")
        option.attrib.update(timestep=str(config["timestep"]), gravity=vector(config["gravity"]), integrator="implicitfast")
        preserve_inertias(source, robot)
        for geom in robot.findall(".//body/geom"):
            if geom.attrib["name"].endswith("_collision"):
                geom.attrib.update(group="3", rgba="0.23 0.65 0.88 0.55")
        link6 = robot.find(".//body[@name='Link6']")
        ET.SubElement(link6, "site", name=EE_SITE, pos="0 0 0", size="0.01", rgba="1 0.48 0.12 1")
        add_position_control(source, robot, config)
        write_xml(robot, staging / "robot.xml")
        write_xml(make_scene(), staging / "scene.xml")
        model = mujoco.MjModel.from_xml_path(str(staging / "scene.xml"))
        manifest = {
            "source_repository": REPOSITORY,
            "source_revision": REVISION,
            "source_file_sha256": SOURCE_HASHES,
            "config_sha256": hashlib.sha256(config_data).hexdigest(),
            "mujoco_version": mujoco.__version__,
            "nq": model.nq,
            "nv": model.nv,
            "nu": model.nu,
            "mass_kg": float(model.body_mass.sum()),
            "joint_names": list(JOINT_NAMES),
            "end_effector_reference_site": EE_SITE,
            "generated_sha256": {
                name: hashlib.sha256((staging / name).read_bytes()).hexdigest()
                for name in ("robot.xml", "scene.xml")
            },
        }
        (staging / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        dest_meshes = output_dir / "meshes"
        dest_meshes.mkdir(exist_ok=True)
        for mesh in (staging / "meshes").iterdir():
            mesh.replace(dest_meshes / mesh.name)
        for name in ("robot.xml", "scene.xml", "manifest.json"):
            (staging / name).replace(output_dir / name)
    return manifest


def main():
    """Build the current configuration and print the generated scene path."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    try:
        cache = require_description()
        manifest = build_description(cache, ROBOT_DIR, ROBOT_DIR / "config.yaml")
    except (OSError, ValueError) as error:
        parser.exit(1, f"Nova 5 build failed. {error}\n")
    print(f"Built {ROBOT_DIR / 'scene.xml'} with {manifest['nq']} joints and {manifest['nu']} actuators.")


if __name__ == "__main__":
    main()
