#!/usr/bin/env python3
"""Build the D1 Max MJCF description and flat-ground scene from the vendor URDF."""

import argparse
from copy import deepcopy
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import tempfile
from zipfile import ZipFile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import trimesh
import yaml

if __package__:
    from .download_urdf import resolve_archive, source_urdf_member
else:
    from download_urdf import resolve_archive, source_urdf_member


ROOT = Path(__file__).resolve().parents[2]
ROBOT_DIR = ROOT / "sim/robots/d1_max"
LEGS = ("FAR", "FBL", "RAR", "RBL")


def numbers(values):
    """Format numbers as a space-separated XML attribute value."""
    return " ".join(f"{float(value):.12g}" for value in values)


def write_xml(root, path):
    """Indent the XML elements in place and write a UTF-8 document."""
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


def prepare_meshes(archive, urdf_member, robot, output_dir):
    """Write visual meshes and update the URDF elements in place.

    Convert meshes above MuJoCo's STL face limit to OBJ. Remove the source
    collision elements so the simulation can use primitives for contact.

    Args:
        archive: Open vendor ZIP containing the URDF and its STL meshes.
        urdf_member: ZIP member path identifying the source URDF package.
        robot: URDF root element to update with local visual mesh names.
        output_dir: Directory that will contain the generated meshes.

    Returns:
        Metadata keyed by link name, with mesh bounds and wheel radii in meters.

    Raises:
        ValueError: If a mesh is empty or contains non-finite vertices.
    """
    mesh_dir = output_dir / "meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)
    mesh_prefix = (PurePosixPath(urdf_member).parent.parent / "meshes").as_posix() + "/"
    members = [name for name in archive.namelist() if name.endswith(".STL")]
    entries = {PurePosixPath(name).name: name for name in members}
    # Prefer source meshes next to the URDF over duplicates in ROS install trees.
    entries.update({PurePosixPath(name).name: name for name in members if name.startswith(mesh_prefix)})
    metadata = {}
    for link in robot.findall("link"):
        name = link.attrib["name"]
        mesh_element = link.find("visual/geometry/mesh")
        filename = Path(mesh_element.attrib["filename"]).name
        payload = archive.read(entries[filename])
        mesh = trimesh.load_mesh(io.BytesIO(payload), file_type="stl", process=True)
        original_faces = len(mesh.faces)
        category = "BASE" if name == "BASE_LINK" else name.split("_")[1]
        record = {
            "original_faces": original_faces,
            "bounds": mesh.bounds.tolist(),
        }
        if category == "FOOT":
            record["wheel_radius"] = float(np.linalg.norm(mesh.vertices[:, [0, 2]], axis=1).max())
        if not original_faces or not np.isfinite(mesh.vertices).all():
            raise ValueError(f"Mesh for link {name} must have faces and finite vertex coordinates.")
        if original_faces > 200000:
            filename = Path(filename).with_suffix(".obj").name
            mesh.export(mesh_dir / filename, include_normals=False)
        else:
            (mesh_dir / filename).write_bytes(payload)
        record["visual_faces"] = original_faces
        record["visual_file"] = filename
        metadata[name] = record
        mesh_element.set("filename", filename)
        link.find("visual").set("name", f"{name}_visual")
        for collision in list(link.findall("collision")):
            link.remove(collision)
        print(f"{name}: {original_faces} faces, {filename}", flush=True)
    return metadata


def import_urdf(robot, output_dir):
    """Compile the prepared URDF and return MuJoCo's exported MJCF tree.

    Set the wheel joints to continuous and add MuJoCo compiler options in
    place. Remove the intermediate URDF and MJCF after parsing the result.

    Args:
        robot: Prepared URDF root element with local mesh filenames.
        output_dir: Directory containing the prepared meshes.

    Returns:
        Root element of the MJCF exported by MuJoCo.
    """
    for joint in robot.findall("joint"):
        if joint.attrib["name"].endswith("_FOOT_JOINT"):
            joint.set("type", "continuous")
            joint.find("limit").attrib.pop("lower", None)
            joint.find("limit").attrib.pop("upper", None)
    extension = ET.SubElement(robot, "mujoco")
    ET.SubElement(extension, "compiler", meshdir=str(output_dir / "meshes"),
                  discardvisual="false", fusestatic="false", inertiafromgeom="false")
    with tempfile.TemporaryDirectory(prefix="d1-convert-") as directory:
        urdf_path = Path(directory) / "prepared.urdf"
        mjcf_path = Path(directory) / "imported.xml"
        write_xml(robot, urdf_path)
        model = mujoco.MjModel.from_xml_path(str(urdf_path))
        mujoco.mj_saveLastXML(str(mjcf_path), model)
        return ET.parse(mjcf_path).getroot()


def add_collisions(mjcf, source, mesh_metadata, config):
    """Add primitive collision geoms and exclusions to the MJCF in place.

    Args:
        mjcf: Imported MJCF root containing the robot's visual geoms.
        source: Original URDF root supplying the child joint origins.
        mesh_metadata: Link bounds and wheel radii measured from the meshes.
        config: Simulation settings for geometry, contact, and exclusions.
    """
    collision_config = config["collision"]
    defaults = ET.SubElement(mjcf, "default")
    collision_default = ET.SubElement(defaults, "default", {"class": "collision"})
    ET.SubElement(collision_default, "geom", group="3", contype="1", conaffinity="1",
                  condim="3", density="0", rgba="0.15 0.65 0.85 0.65",
                  friction=numbers(collision_config["friction"]),
                  solref=numbers(collision_config["solref"]), solimp=numbers(collision_config["solimp"]))
    moving_joints = source.findall("joint[@type!='fixed']")
    children = {joint.find("parent").attrib["link"]: joint for joint in moving_joints}
    fixed_links = {joint.find("child").attrib["link"] for joint in source.findall("joint[@type='fixed']")}
    for body in mjcf.findall(".//body"):
        name = body.attrib["name"]
        for visual in body.findall("geom"):
            visual.set("group", "1")
            visual.set("contype", "0")
            visual.set("conaffinity", "0")
        if name in fixed_links:
            # Keep fixed attachments visible without giving them contact proxies.
            continue
        bounds = np.asarray(mesh_metadata[name]["bounds"])
        center, half = bounds.mean(axis=0), np.diff(bounds, axis=0)[0] / 2
        attrs = {"name": f"{name}_collision", "class": "collision"}
        if name == "BASE_LINK" or "_ABAD_" in name:
            attrs.update(type="box", pos=numbers(center), size=numbers(half))
        elif "_FOOT_" in name:
            # Align the cylinder's local Z axis with the wheel axle.
            attrs.update(type="cylinder", pos=numbers([0, center[1], 0]),
                         size=numbers([mesh_metadata[name]["wheel_radius"], half[1]]),
                         quat=numbers([2**-0.5, 2**-0.5, 0, 0]), condim="6")
        else:
            endpoint = np.fromstring(children[name].find("origin").attrib["xyz"], sep=" ")
            radius_key = "hip_capsule_radius" if "_HIP_" in name else "knee_capsule_radius"
            attrs.update(type="capsule", fromto=numbers([0, 0, 0, *endpoint]),
                         size=str(collision_config[radius_key]))
        ET.SubElement(body, "geom", attrs)
    if collision_config["exclude_base_hip"]:
        contact = ET.SubElement(mjcf, "contact")
        for leg in LEGS:
            ET.SubElement(contact, "exclude", body1="BASE_LINK", body2=f"{leg}_HIP_LINK")


def configure_robot(mjcf, source, mesh_metadata, config):
    """Apply the D1 Max simulation settings to the imported MJCF in place.

    Add a floating base, collision geoms, torque actuators, and a virtual IMU.
    Preserve the original masses, centers of mass, and full inertia tensors.

    Args:
        mjcf: Imported MJCF root to update.
        source: Original URDF root with inertial properties and joint limits.
        mesh_metadata: Mesh measurements used for collision geometry.
        config: Simulation settings for the base, joints, and contacts.

    Raises:
        ValueError: If a URDF inertial frame has a nonzero rotation.
    """
    mjcf.set("model", "d1_max")
    compiler = mjcf.find("compiler")
    compiler.set("meshdir", "meshes")
    compiler.set("inertiafromgeom", "false")
    compiler.set("fusestatic", "false")
    compiler.set("angle", "radian")
    for mesh in mjcf.findall("asset/mesh"):
        mesh.set("file", Path(mesh.attrib["file"]).name)
    option = mjcf.find("option")
    if option is None:
        option = ET.SubElement(mjcf, "option")
    option.attrib.update(timestep=str(config["timestep"]), gravity=numbers(config["gravity"]),
                         integrator="implicitfast", cone="elliptic", iterations="100")
    root_body = mjcf.find("worldbody/body")
    root_body.set("pos", numbers([0, 0, config["default_base_height"]]))
    ET.SubElement(root_body, "freejoint", name="floating_base")
    # Restore the full URDF tensors to avoid rounding the principal moments.
    links = {link.attrib["name"]: link for link in source.findall("link")}
    for body in mjcf.findall(".//body"):
        original = links[body.attrib["name"]].find("inertial")
        mass = original.find("mass").attrib["value"]
        inertial = body.find("inertial")
        if float(mass) == 0.0:
            # Fixed massless attachments do not need an inertia element in MJCF.
            if inertial is not None:
                body.remove(inertial)
            continue
        origin = original.find("origin")
        if np.any(np.fromstring(origin.attrib.get("rpy", "0 0 0"), sep=" ")):
            raise ValueError("Inertia conversion requires zero roll, pitch, and yaw in the URDF inertial frame.")
        inertia = original.find("inertia").attrib
        inertial.attrib.clear()
        inertial.attrib.update(pos=origin.attrib["xyz"], mass=mass,
                              fullinertia=" ".join(inertia[key] for key in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")))
    add_collisions(mjcf, source, mesh_metadata, config)
    actuator = ET.SubElement(mjcf, "actuator")
    for original in source.findall("joint[@type!='fixed']"):
        name = original.attrib["name"]
        joint = mjcf.find(f".//joint[@name='{name}']")
        wheel = name.endswith("_FOOT_JOINT")
        params = config["wheel_joint" if wheel else "leg_joint"]
        joint.set("damping", str(params["damping"]))
        joint.set("armature", str(params["armature"]))
        if wheel:
            joint.set("limited", "false")
            joint.attrib.pop("range", None)
        effort = float(original.find("limit").attrib["effort"])
        ET.SubElement(actuator, "motor", name=name.replace("_JOINT", "_MOTOR"), joint=name,
                      gear="1", ctrllimited="true", ctrlrange=numbers([-effort, effort]),
                      forcelimited="true", forcerange=numbers([-effort, effort]))
    ET.SubElement(root_body, "site", name="base_imu", pos="0 0 0", size="0.01", group="4")
    sensors = ET.SubElement(mjcf, "sensor")
    ET.SubElement(sensors, "framequat", name="base_orientation", objtype="body", objname="BASE_LINK")
    ET.SubElement(sensors, "gyro", name="base_gyro", site="base_imu")
    ET.SubElement(sensors, "accelerometer", name="base_accelerometer", site="base_imu")


def wheel_pose(model, leg_angles, clearance):
    """Return a level base pose with the lowest tire rim at the requested clearance in meters."""
    data = mujoco.MjData(model)
    data.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]
    for leg in LEGS:
        for kind in ("ABAD", "HIP", "KNEE", "FOOT"):
            data.joint(f"{leg}_{kind}_JOINT").qpos[0] = leg_angles[leg][kind]
    mujoco.mj_forward(model, data)
    bottoms = []
    for leg in LEGS:
        geom = model.geom(f"{leg}_FOOT_LINK_collision")
        axis_z = data.geom_xmat[geom.id].reshape(3, 3)[2, 2]
        radius, half_width = geom.size[:2]
        # Project the cylinder radius and half width onto world Z.
        radial_z = radius * np.sqrt(max(0.0, 1 - axis_z**2))
        bottoms.append(data.geom_xpos[geom.id, 2] - radial_z - half_width * abs(axis_z))
    data.qpos[2] = clearance - min(bottoms)
    return data.qpos.copy()


def add_keyframes(mjcf, output_dir, config):
    """Append the test poses and shared ground-level stance to the robot MJCF."""
    temporary = output_dir / ".keyframe-model.xml"
    write_xml(mjcf, temporary)
    try:
        model = mujoco.MjModel.from_xml_path(str(temporary))
    finally:
        temporary.unlink(missing_ok=True)
    home = wheel_pose(model, config["nominal_angles"], config["home_ground_clearance"])
    keyframes = ET.SubElement(mjcf, "keyframe")
    ET.SubElement(keyframes, "key", name="home", qpos=numbers(home))
    drop = home.copy()
    drop[2] += config["drop_height"]
    ET.SubElement(keyframes, "key", name="drop", qpos=numbers(drop))
    standing = wheel_pose(model, config["standing_angles"], 0.0)
    ET.SubElement(keyframes, "key", name="standing", qpos=numbers(standing))


def make_scene(output_dir):
    """Write a flat-ground scene that includes the adjacent robot description."""
    scene = ET.Element("mujoco", model="d1_max_flat_ground")
    ET.SubElement(scene, "include", file="robot.xml")
    ET.SubElement(scene, "statistic", center="0 0 0.3", extent="1.5")
    visual = ET.SubElement(scene, "visual")
    ET.SubElement(visual, "global", azimuth="135", elevation="-20", offwidth="960", offheight="720")
    ET.SubElement(visual, "headlight", ambient="0.4 0.4 0.4", diffuse="0.7 0.7 0.7")
    asset = ET.SubElement(scene, "asset")
    ET.SubElement(asset, "texture", name="ground_texture", type="2d", builtin="checker", width="512", height="512",
                  rgb1="0.19 0.23 0.28", rgb2="0.27 0.32 0.38")
    ET.SubElement(asset, "material", name="ground_material", texture="ground_texture", texrepeat="4 4", reflectance="0.1")
    world = ET.SubElement(scene, "worldbody")
    ET.SubElement(world, "light", pos="0 -1 3", dir="0 0 -1", directional="true")
    ET.SubElement(world, "geom", name="ground", type="plane", size="0 0 0.1", material="ground_material",
                  **{"class": "collision"}, group="0", rgba="1 1 1 1", condim="6")
    write_xml(scene, output_dir / "scene.xml")


def main():
    """Build and compile the robot and scene, then write the build manifest."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, help="Use a local URDF ZIP instead of the official cache entry.")
    parser.add_argument("--output-dir", type=Path, default=ROBOT_DIR)
    args = parser.parse_args()
    try:
        archive_path, archive_checksum = resolve_archive(args.archive)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    output_dir = args.output_dir.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    config = yaml.safe_load((ROBOT_DIR / "d1_max_model.yaml").read_text())
    with ZipFile(archive_path) as archive:
        urdf_member = source_urdf_member(archive)
        source_bytes = archive.read(urdf_member)
        source = ET.fromstring(source_bytes)
        prepared = deepcopy(source)
        mesh_metadata = prepare_meshes(archive, urdf_member, prepared, output_dir)
    mjcf = import_urdf(prepared, output_dir)
    configure_robot(mjcf, source, mesh_metadata, config)
    add_keyframes(mjcf, output_dir, config)
    write_xml(mjcf, output_dir / "robot.xml")
    make_scene(output_dir)
    model = mujoco.MjModel.from_xml_path(str(output_dir / "scene.xml"))
    joints = []
    for original in source.findall("joint[@type!='fixed']"):
        name = original.attrib["name"]
        joint = model.joint(name)
        motor_name = name.replace("_JOINT", "_MOTOR")
        joints.append({"name": name, "qpos_index": int(joint.qposadr[0]), "qvel_index": int(joint.dofadr[0]),
                       "actuator_index": model.actuator(motor_name).id,
                       "continuous": not bool(joint.limited[0]), "source_limit": original.find("limit").attrib})
    metadata = {
        "archive": archive_path.name, "archive_sha256": archive_checksum,
        "urdf_sha256": hashlib.sha256(source_bytes).hexdigest(), "mujoco_version": mujoco.__version__,
        "link_count": len(source.findall("link")), "joint_count": len(joints),
        "fixed_joint_count": len(source.findall("joint[@type='fixed']")), "nq": model.nq, "nv": model.nv,
        "nu": model.nu, "mass_kg": float(model.body_mass.sum()),
        "home_qpos": model.key("home").qpos.tolist(), "standing_qpos": model.key("standing").qpos.tolist(),
        "meshes": mesh_metadata, "joints": joints, "simulation_assumptions": config,
    }
    (output_dir / "manifest.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2) + "\n")
    print(f"Generated {output_dir}: nq={model.nq}, nv={model.nv}, nu={model.nu}, mass={metadata['mass_kg']:.5f} kg")


if __name__ == "__main__":
    main()
