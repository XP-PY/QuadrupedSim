#!/usr/bin/env python3
"""Build the Nova 5 tabletop MJCF with a gripper and wrist camera."""

import argparse
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[2]
ARM_DIR = ROOT / "sim/robots/dobot_nova5"
SCENE_DIR = ROOT / "sim/scenes/visual_grasping/nova5_tabletop"


def vector(values):
    """Format a sequence of numbers for an MJCF attribute."""
    return " ".join(f"{value:.12g}" for value in values)


def add_box(parent, name, center, size, color, **attributes):
    """Add a box from its full dimensions in meters and return its geom."""
    return ET.SubElement(
        parent, "geom", name=name, type="box", pos=vector(center),
        size=vector(np.asarray(size) / 2), rgba=vector(color), **attributes,
    )


def add_table(world, config, *, floor_z=None, multi_object=False, bare=False):
    """Add the workbench and props with the tabletop at zero by default.

    Args:
        world: MJCF worldbody receiving the fixed and movable objects.
        config: Table dimensions and prop positions.
        floor_z: Optional floor height in meters that determines the tabletop height.
        multi_object: Instantiate the named layout instead of the single target.
        bare: Leave all props and markers to a separate scene builder.
    """
    table = config["table"]
    x, y = table["center_xy_m"]
    length, width, thickness = table["size_m"]
    height = table["height_m"]
    surface = 0.0 if floor_z is None else floor_z + height
    leg_height = height - thickness
    finish = (0.42, 0.47, 0.49, 1)
    add_box(world, "tabletop", (x, y, surface - thickness / 2), table["size_m"], finish)
    for index, (dx, dy) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
        leg_x = x + dx * (length / 2 - 0.06)
        leg_y = y + dy * (width / 2 - 0.06)
        add_box(world, f"table_leg_{index}", (leg_x, leg_y, surface - height + leg_height / 2),
                (0.05, 0.05, leg_height), finish)
    ET.SubElement(world, "geom", name="floor", type="plane", pos=vector((0, 0, surface - height)),
                  size="0 0 0.1", rgba="0.23 0.26 0.29 1")
    ET.SubElement(world, "light", name="work_light", pos="0.4 -0.4 1.9",
                  dir="0 0 -1", directional="true")

    if bare:
        return
    obstacle = config["obstacle"]
    obstacle_size = obstacle["size_m"]
    add_box(world, "obstacle", (*obstacle["center_xy_m"], surface + obstacle_size[2] / 2),
            obstacle_size, (0.84, 0.67, 0.19, 1))
    add_box(world, "placement_marker", (*config["placement_xy_m"], surface + 0.001),
            (0.12, 0.12, 0.002), (0.19, 0.52, 0.37, 1), contype="0", conaffinity="0")

    if multi_object:
        for name, instance in config["multi_object"].items():
            target = {**config[instance["prototype"]], **instance}
            add_object(world, name, target, surface)
    else:
        add_object(world, "target", config["target"], surface)


def add_object(world, name, target, surface):
    """Add one independently movable object with unique body and geometry names."""
    size = target["size_m"]
    # Put the free-body reference at the center of its main graspable section.
    body = ET.SubElement(world, "body", name=name,
                         pos=vector((*target["center_xy_m"], surface + size / 2 + 0.001)))
    ET.SubElement(body, "freejoint", name=f"{name}_free")
    if target.get("shape") == "bottle":
        mass = target["mass_kg"]
        # Keep the original single-bottle geometry names for existing consumers.
        prefix = "bottle" if name == "target" else name
        for part, radius, height, center_z, ratio, color in (
            ("body", target["radius_m"], size, 0.0, 0.90, "0.18 0.45 0.80 1"),
            ("cap", target["cap_radius_m"], target["cap_height_m"],
             (size + target["cap_height_m"]) / 2, 0.10, "0.92 0.85 0.16 1"),
        ):
            ET.SubElement(body, "geom", name=f"{prefix}_{part}", type="cylinder", rgba=color,
                          pos=vector((0, 0, center_z)), size=vector((radius, height / 2)),
                          mass=str(mass * ratio), friction="0.9 0.01 0.001")
    else:
        add_box(body, f"{name}_cube", (0, 0, 0), (size,) * 3, (0.89, 0.14, 0.12, 1),
                mass=vector((target["mass_kg"],)), friction="0.9 0.01 0.001")


def add_gripper(root, flange, config):
    """Mount both fingers and couple their closing motion to one actuator."""
    mount = ET.SubElement(flange, "body", name="gripper_mount",
                          pos=vector(config["mount_xyz_m"]), gravcomp="1")
    palm = config["palm_size_m"]
    add_box(mount, "gripper_palm", (0, 0, palm[2] / 2), palm,
            (0.25, 0.28, 0.32, 1), mass="0.24")
    ET.SubElement(mount, "site", name="gripper_tcp", pos=vector((0, 0, config["tcp_z_m"])),
                  size="0.005", rgba="0.2 0.9 0.4 1", group="4")

    finger = config["finger_size_m"]
    offset = (config["open_width_m"] + finger[0]) / 2
    travel = config["finger_travel_m"]
    for side, sign in (("left", 1), ("right", -1)):
        jaw = ET.SubElement(mount, "body", name=f"{side}_finger",
                            pos=vector((sign * offset, 0, config["finger_center_z_m"])),
                            gravcomp="1")
        ET.SubElement(jaw, "joint", name=f"{side}_finger_joint", type="slide",
                      axis=vector((-sign, 0, 0)), range=vector((0, travel)),
                      damping="4", armature="0.003")
        add_box(jaw, f"{side}_pad", (0, 0, 0), finger, (0.12, 0.15, 0.18, 1),
                mass="0.045", friction="1.4 0.018 0.001", condim="4")

    equality = ET.SubElement(root, "equality")
    # A compliant symmetry constraint lets both fingers react to contact.
    ET.SubElement(equality, "joint", name="symmetric_gripper",
                  joint1="left_finger_joint", joint2="right_finger_joint",
                  polycoef="0 1 0 0 0", solref="0.006 1")
    ET.SubElement(root.find("actuator"), "position", name="gripper_close",
                  joint="left_finger_joint", kp="2000", kv="16",
                  ctrlrange=vector((0, travel)), forcerange="-28 28")


def add_wrist_camera(flange, config):
    """Attach a camera and aim its optical axis between and beyond the jaws.

    Raises:
        ValueError: If the viewing direction cannot be oriented with the wrist up axis.
    """
    position = np.array(config["mount_xyz_m"])
    forward = np.array(config["aim_xyz_m"]) - position
    right = np.cross(forward, (0, -1, 0))
    right_norm = np.linalg.norm(right)
    if right_norm < 1e-9:
        raise ValueError("The wrist camera must aim away from its mount and out of the Link6 Y axis.")
    right /= right_norm
    forward /= np.linalg.norm(forward)
    up = np.cross(right, forward)
    bracket = ET.SubElement(flange, "body", name="wrist_camera_mount", gravcomp="1")
    add_box(bracket, "camera_bracket", (position[0], position[1] / 2, 0.018),
            (0.018, abs(position[1]) + 0.018, 0.022), (0.22, 0.25, 0.29, 1),
            mass="0.025")
    add_box(bracket, "camera_housing", position - forward * 0.022,
            config["housing_size_m"], (0.10, 0.42, 0.50, 1), mass="0.085")
    ET.SubElement(bracket, "camera", name="wrist_camera", pos=vector(position),
                  xyaxes=vector((*right, *up)), fovy=str(config["fovy_deg"]),
                  resolution=vector(config["resolution"]))


def import_component(root, path, destination):
    """Load a standalone MJCF and rebase its mesh paths for the assembled scene."""
    if not path.is_file():
        raise ValueError(f"Missing {path}. Run python scripts/ctag2f120d/build_tool.py first.")
    model = ET.parse(path).getroot()
    for mesh in model.findall("asset/mesh"):
        source = path.parent / mesh.get("file")
        mesh.set("file", Path(os.path.relpath(source, destination.parent)).as_posix())
        root.find("asset").append(mesh)
    return model


def adjust_bracket(flange, mount):
    """Rotate the 418-02 bracket and lens about the fastener axis in Link6.

    The freshly imported visual mesh and collision box are already at the CAD
    angle. Apply only the change in pitch to their poses and the lens position.
    The sensor body itself uses the absolute pitch in the flange frame.

    Returns:
        The adjusted optical center in meters, or the configured fixed position
        for an installation without a pivot.
    """
    if "pivot_m" not in mount:
        return mount["position_m"]

    pivot = np.asarray(mount["pivot_m"])
    delta = np.deg2rad(mount["tilt_deg"] - mount["cad_tilt_deg"])
    c, s = np.cos(delta), np.sin(delta)
    rotation = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    for name in ("ctek_bracket", "camera_bracket"):
        geom = flange.find(f"body[@name='gripper_mount']/geom[@name='{name}']")
        if geom is None:
            raise ValueError(f"Missing {name}. Rebuild the CTAG2F120D tool from STEP.")
        pos = np.fromstring(geom.get("pos", "0 0 0"), sep=" ")
        angles = np.fromstring(geom.get("euler", "0 0 0"), sep=" ")
        angles[0] += delta
        geom.set("pos", vector(pivot + rotation @ (pos - pivot)))
        geom.set("euler", vector(angles))
    return pivot + rotation @ (mount["cad_position_m"] - pivot)


def mount_sensor(root, flange, mount, destination):
    """Place the optical-frame model on Link6 and assign the wrist stream names."""
    sensor = mount["sensor"]
    model = import_component(root, ROOT / "sim/sensors" / sensor / "camera.xml", destination)
    body = model.find("worldbody/body")
    if body is None or body.find("camera") is None:
        raise ValueError(f"Expected a sensor body with a camera in {sensor}/camera.xml.")
    body.set("name", "wrist_camera_mount")
    body.set("pos", vector(adjust_bracket(flange, mount)))
    body.set("euler", vector((np.deg2rad(mount["tilt_deg"]), 0, 0)))
    body.find("camera").set("name", "wrist_camera")
    flange.append(body)


def attach_tool(root, flange, config, destination):
    """Install one shared end effector in either tabletop layout.

    Returns:
        The tool profile used for selecting matching joint keyframes.
    """
    path = ROOT / "sim/robots/ctag2f120d/tool.xml"
    profile = config["tool"]
    if profile == "auto":
        profile = "ctag2f120d" if path.is_file() else "simple"
        if profile == "simple" and (ROOT / "assert/ctek/CTAG2F120D_gemini305.STEP").exists():
            raise ValueError("Build the vendor tool with python scripts/ctag2f120d/build_tool.py first.")
    if profile == "simple":
        add_gripper(root, flange, config["gripper"])
        add_wrist_camera(flange, config["camera"])
    elif profile == "ctag2f120d":
        tool = import_component(root, path, destination)
        if tool.find(".//camera") is not None:
            raise ValueError("Rebuild the legacy combined tool with python scripts/ctag2f120d/build_tool.py.")
        flange.extend(tool.find("worldbody"))
        mount_sensor(root, flange, config["wrist_mount"], destination)
        equality = root.find("equality")
        if equality is None:
            equality = ET.SubElement(root, "equality")
        equality.extend(tool.find("equality"))
        root.find("actuator").extend(tool.find("actuator"))
    else:
        raise ValueError(f"Unknown end effector: {profile}")
    print(f"Using end effector: {profile}")
    return profile


def write_scene(root, destination, arm_poses, arm_joints):
    """Add reference poses and publish the scene after MuJoCo validates it.

    Args:
        root: Composed MJCF with the old keyframes removed.
        destination: Output file beside the source configuration.
        arm_poses: Named six-axis position targets in radians.
        arm_joints: Arm joint names in the same order as the position targets.
    """
    # The offscreen framebuffer must also fit full-resolution wrist streams.
    camera = root.find(".//camera[@name='wrist_camera']")
    width, height = map(int, camera.get("resolution").split())
    display = root.find("visual/global")
    for key, pixels in (("offwidth", width), ("offheight", height)):
        if pixels > int(display.get(key, "0")):
            display.set(key, str(pixels))
    with NamedTemporaryFile(prefix=".tabletop-build-", suffix=".xml", dir=destination.parent,
                            delete=False) as stream:
        staged = Path(stream.name)
    try:
        tree = ET.ElementTree(root)
        tree.write(staged, encoding="utf-8", xml_declaration=True)
        model = mujoco.MjModel.from_xml_path(str(staged))
        qpos_addresses = [model.joint(name).qposadr[0] for name in arm_joints]
        control_indices = [model.actuator(f"{name}_position").id for name in arm_joints]
        keyframes = ET.SubElement(root, "keyframe")
        # Leave scene joints and the free object at their default positions.
        for name, angles in arm_poses.items():
            qpos = model.qpos0.copy()
            qpos[qpos_addresses] = angles
            ctrl = np.zeros(model.nu)
            ctrl[control_indices] = angles
            ET.SubElement(keyframes, "key", name=name, qpos=vector(qpos), ctrl=vector(ctrl))
        ET.indent(root, space="  ")
        tree.write(staged, encoding="utf-8", xml_declaration=True)
        mujoco.MjModel.from_xml_path(str(staged))
        staged.chmod(0o644)
        staged.replace(destination)
    finally:
        staged.unlink(missing_ok=True)


def build_scene(config, destination, *, multi_object=False, populate=None, include_table=True):
    """Assemble the arm, leaving the entire workspace to populate for imported arenas."""
    root = ET.parse(ARM_DIR / "robot.xml").getroot()
    root.set("model", "nova5_tabletop")
    compiler = root.find("compiler")
    compiler.attrib.pop("meshdir")
    # Keep the arm inertials and derive inertia for the newly added bodies.
    compiler.set("inertiafromgeom", "auto")
    for mesh in root.findall("asset/mesh"):
        path = ARM_DIR / "meshes" / mesh.get("file")
        mesh.set("file", Path(os.path.relpath(path, destination.parent)).as_posix())

    world = root.find("worldbody")
    flange = world.find(".//body[@name='Link6']")
    if include_table:
        add_table(world, config, multi_object=multi_object, bare=populate is not None)
    if populate is not None:
        populate(root, destination)
    profile = attach_tool(root, flange, config, destination)
    ET.SubElement(root, "statistic", center="0.25 0 0.24", extent="1.25")
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", azimuth="135", elevation="-25", offwidth="960", offheight="640")
    ET.SubElement(visual, "map", znear="0.005")

    old_keyframes = root.find("keyframe")
    root.remove(old_keyframes)
    arm_poses = {key.get("name"): np.fromstring(key.get("qpos"), sep=" ") for key in old_keyframes}
    arm_poses["observe"] = config["observation_joints_rad"][profile]

    write_scene(root, destination, arm_poses, [f"joint{index}" for index in range(1, 7)])


def main():
    """Generate the tabletop scene on top of the existing fixed-base arm."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target", choices=("box", "bottle", "multi_object"), default="box",
                        help="Build the cube, bottle, or multi-object layout.")
    options = parser.parse_args()
    scene = SCENE_DIR / ("scene.xml" if options.target == "box" else f"{options.target}.xml")
    if not (ARM_DIR / "robot.xml").is_file():
        parser.error("Build the Nova 5 first with python scripts/dobot_nova5/build_nova5_model.py.")
    try:
        config = yaml.safe_load((SCENE_DIR / "config.yaml").read_text(encoding="utf-8"))
        if options.target == "bottle":
            config["target"] = config["bottle"]
        build_scene(config, scene, multi_object=options.target == "multi_object")
    except (OSError, ValueError, KeyError) as error:
        parser.exit(1, f"Tabletop scene build failed. {error}\n")
    print(f"Built {scene.relative_to(ROOT)}.")


if __name__ == "__main__":
    main()
