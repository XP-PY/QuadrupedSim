#!/usr/bin/env python3
"""Export independent CTAG2F120D and Gemini 305 models from one vendor STEP."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import trimesh
import yaml

if __package__:
    from .geometry import CAD_TILT_RAD, read_assembly
else:
    from geometry import CAD_TILT_RAD, read_assembly


ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / "sim/robots/ctag2f120d"
SENSOR = ROOT / "sim/sensors/gemini305"
STEP = ROOT / "assert/ctek/CTAG2F120D_gemini305.STEP"
# CAD dimensions in mm, in the positive-X half of the flange XZ plane.
INNER = np.array([15.0, 170.90])
PIVOT = np.array([32.320508, 160.90])
RADIUS = 65.0
# The supplied rubber inserts overlap by 0.873 mm. Reference the uncompressed pad.
HALF_OFFSET = 6.5
CAD_ANGLE = np.arcsin((-HALF_OFFSET - 0.4365) / RADIUS)
METAL = "0.64 0.69 0.74 1"
GRAPHITE = "0.17 0.195 0.22 1"
BLACK = "0.07 0.08 0.095 1"
STEEL = "0.38 0.43 0.49 1"


def vector(values):
    """Format a numeric vector in MJCF precision."""
    return " ".join(f"{v:.12g}" for v in values)


def ry(angle):
    """Rotate a point about a link's local Y pin."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def linkage(theta):
    """Solve the parallel linkage in the XZ plane at a given carrier angle.

    Returns:
        Fingertip and crank pins in mm, then absolute crank, rocker and
        actuator-rod angles from +Z toward +X in radians.
    """
    tip = PIVOT + RADIUS * np.array([np.sin(theta), np.cos(theta)])
    x, z = tip - INNER
    d = np.hypot(x, z)
    # The crank (40 mm) and outer rocker (65 mm) meet on the outward branch.
    crank = np.arctan2(x, z) + np.arccos((40**2 + d**2 - 65**2) / (80 * d))
    pin = INNER + 40 * np.array([np.sin(crank), np.cos(crank)])
    rocker = np.arctan2(*(tip - pin))
    drive = np.arcsin((pin[0] - 23.007) / 40)
    return tip, pin, crank, rocker, drive


def couplings(open_angle, travel):
    """Fit the unloaded outer links to MJCF quartic joints with exact open zeros."""
    q = np.linspace(0, travel, 151)
    values = np.array([linkage(open_angle - angle)[2:] for angle in q])
    crank, rocker, drive = (values - values[0]).T
    targets = np.column_stack((-crank, crank - rocker, drive - crank))
    coefficients = np.linalg.lstsq(np.vander(q, 5, increasing=True)[:, 1:], targets, rcond=None)[0]
    return dict(zip(("crank", "rocker", "drive"), np.column_stack((np.zeros(3), coefficients.T))))


def box(body, name, center, dimensions, mass, angle=0, *, tilt=0, **attributes):
    """Add a hidden contact proxy that collides with external geometry only."""
    ET.SubElement(body, "geom", name=name, type="box", pos=vector(center),
                  size=vector(np.array(dimensions) / 2), euler=vector((tilt, angle, 0)),
                  mass=str(mass), group="3", contype="2", conaffinity="1",
                  rgba="0 0 0 0", **attributes)


def visual(root, folder, body, name, triangles, rgba):
    """Write a meter-scale, link-local mesh and reference it as visual-only."""
    path = Path("meshes") / f"{name}.stl"
    mesh = trimesh.Trimesh(vertices=triangles.reshape(-1, 3) / 1000,
                           faces=np.arange(len(triangles) * 3).reshape(-1, 3), process=False)
    mesh.export(folder / path)
    asset = "ctek_" + name
    ET.SubElement(root.find("asset"), "mesh", name=asset, file=path.as_posix())
    ET.SubElement(body, "geom", name=asset, type="mesh", mesh=asset, group="1",
                  density="0", contype="0", conaffinity="0", rgba=rgba)


def moving(root, parent, name, pos, axis, travel, coeff):
    """Add a revolute link and couple passive links to the master closing joint."""
    body = ET.SubElement(parent, "body", name=name, pos=vector(pos), gravcomp="1")
    # Retain the ROS driver's joint names on the two carriers.
    stem = name.replace("_carrier", "_finger")
    joint = stem + ("_counter_joint" if name.endswith("_finger") else "_joint")
    primary = joint == "left_finger_joint"
    ET.SubElement(body, "joint", name=joint, type="hinge", axis=vector((0, axis, 0)),
                  range=vector((0, travel)), limited="true" if primary else "false",
                  armature="0.0001", damping="0.002")
    if not primary:
        ET.SubElement(root.find("equality"), "joint", joint1=joint, joint2="left_finger_joint",
                      polycoef=vector(coeff), solref="0.004 1", solimp="0.999 0.9999 0.001")
    return body


def add_side(root, folder, mount, groups, side, sign, cfg, theta, travel):
    """Reconstruct one mirrored four-bar with a parallel pad and visible drive train."""
    def xyz(point):
        """Embed a positive-half XZ point in the mirrored flange coordinate system."""
        return np.array([sign * point[0], 0, point[1]])

    def mesh(body, part, pivot, rotation, color):
        """Express CAD triangles relative to the moving link in its open pose."""
        name = side + "_" + part
        triangles = (groups[name] - xyz(pivot)) @ ry(sign * rotation).T
        visual(root, folder, body, name, triangles, color)

    tip, pin, crank, rocker, drive = linkage(theta)
    old_tip, old_pin, old_crank, old_rocker, old_drive = linkage(CAD_ANGLE)
    mass = cfg["mass_kg"]
    direct = [0, 1, 0, 0, 0]
    fit = couplings(theta, travel)
    carrier = moving(root, mount, side + "_carrier", xyz(PIVOT) / 1000, -sign, travel, direct)
    mesh(carrier, "carrier", PIVOT, theta - CAD_ANGLE, METAL)
    box(carrier, side + "_carrier_box", xyz(tip - PIVOT) / 2000,
        (0.012, 0.043, 0.077), mass["carrier"], sign * theta)
    finger = moving(root, carrier, side + "_finger", xyz(tip - PIVOT) / 1000, sign, travel, direct)
    for part, color in (("holder", STEEL), ("back", GRAPHITE), ("pad", BLACK)):
        mesh(finger, part, old_tip, 0, color)
    box(finger, side + "_pad", (-sign * 0.016070508, 0, 0.0535), (0.0195, 0.040, 0.065),
        mass["finger"] * 0.7, friction="1.4 0.018 0.001", condim="4")
    box(finger, side + "_holder_box", (-sign * 0.008, 0, 0.0085),
        (0.028, 0.028, 0.029), mass["finger"] * 0.3)
    follower = moving(root, mount, side + "_follower", xyz(INNER) / 1000, -sign, travel, direct)
    mesh(follower, "follower", INNER, theta - CAD_ANGLE, STEEL)
    box(follower, side + "_inner_box", xyz(tip - PIVOT) / 2000,
        (0.013, 0.028, 0.077), mass["follower"], sign * theta)
    lever = moving(root, mount, side + "_crank", xyz(INNER) / 1000, -sign, travel, fit["crank"])
    mesh(lever, "crank", INNER, crank - old_crank, GRAPHITE)
    box(lever, side + "_crank_box", xyz(pin - INNER) / 2000,
        (0.012, 0.056, 0.052), mass["crank"], sign * crank)
    outer = moving(root, lever, side + "_rocker", xyz(pin - INNER) / 1000, -sign, travel, fit["rocker"])
    mesh(outer, "rocker", old_pin, rocker - old_rocker, STEEL)
    box(outer, side + "_rocker_box", xyz(tip - pin) / 2000,
        (0.012, 0.030, 0.077), mass["rocker"], sign * rocker)
    rod = moving(root, lever, side + "_drive", xyz(pin - INNER) / 1000, sign, travel, fit["drive"])
    mesh(rod, "drive", old_pin, drive - old_drive, METAL)
    box(rod, side + "_drive_box", ry(sign * drive) @ [0, 0, -0.020],
        (0.012, 0.017, 0.052), mass["drive"], sign * drive)


def build_gripper(groups, cfg, folder):
    """Build the gripper with its mating flange and fixed 418-02 bracket."""
    (folder / "meshes").mkdir()
    root = ET.Element("mujoco", model="ctag2f120d")
    ET.SubElement(root, "compiler", angle="radian", fusestatic="false")
    ET.SubElement(root, "asset")
    world = ET.SubElement(root, "worldbody")
    ET.SubElement(root, "equality")
    mount = ET.SubElement(world, "body", name="gripper_mount", gravcomp="1")
    mass = cfg["mass_kg"]
    visual(root, folder, mount, "flange", groups["flange"], METAL)
    visual(root, folder, mount, "housing", groups["housing"], GRAPHITE)
    box(mount, "gripper_palm", (0, 0, 0.096), (0.085, 0.082, 0.172), mass["housing"])
    box(mount, "flange_box", (0, 0.021, 0.01225), (0.075, 0.117, 0.0245), mass["flange"])
    ET.SubElement(mount, "site", name="gripper_tcp", pos=vector((0, 0, cfg["tcp_z_m"])),
                  size="0.004", rgba="0.2 0.9 0.4 0", group="4")
    theta = np.arcsin((500 * cfg["max_gap_m"] - HALF_OFFSET) / RADIUS)
    travel = theta + np.arcsin(HALF_OFFSET / RADIUS)
    for side, sign in (("left", 1), ("right", -1)):
        add_side(root, folder, mount, groups, side, sign, cfg, theta, travel)
    visual(root, folder, mount, "bracket", groups["bracket"], METAL)
    box(mount, "camera_bracket", (0, 0.095, -0.003), (0.040, 0.070, 0.012),
        mass["bracket"], tilt=CAD_TILT_RAD)
    drive = cfg["drive"]
    ET.SubElement(ET.SubElement(root, "actuator"), "position", name="gripper_close",
                  joint="left_finger_joint", kp=str(drive["kp"]), kv=str(drive["kv"]),
                  ctrlrange=vector((0, travel)),
                  forcerange=vector((-drive["max_torque_nm"], drive["max_torque_nm"])))
    validate_model(root, folder / "tool.xml")


def build_camera(triangles, cfg, folder):
    """Build the standalone sensor in optical coordinates, with no flange pose."""
    (folder / "meshes").mkdir()
    root = ET.Element("mujoco", model="gemini305")
    ET.SubElement(root, "compiler", angle="radian", fusestatic="false")
    ET.SubElement(root, "asset")
    body = ET.SubElement(ET.SubElement(root, "worldbody"), "body", name="gemini305", gravcomp="1")
    visual(root, folder, body, "gemini305", triangles, BLACK)
    size = cfg["housing_size_m"]
    box(body, "camera_housing", (0, 0, -size[2] / 2), size, cfg["mass_kg"])
    # MuJoCo looks down -Z with +Y up. The sensor uses +Z forward and +Y down.
    ET.SubElement(body, "camera", name="gemini305", pos="0 0 0", xyaxes="1 0 0 0 -1 0",
                  fovy=str(cfg["fovy_deg"]), resolution=vector(cfg["resolution"]))
    validate_model(root, folder / "camera.xml")


def validate_model(root, path):
    """Write a staged MJCF and compile it with its own meshes before publication."""
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
    mujoco.MjModel.from_xml_path(str(path))


def publish(folder, destination, filename):
    """Install generated assets without touching the user-maintained configuration."""
    (destination / "meshes").mkdir(exist_ok=True)
    for file in (folder / "meshes").glob("*.stl"):
        file.replace(destination / "meshes" / file.name)
    (folder / filename).replace(destination / filename)
    print(f"Built and validated {(destination / filename).relative_to(ROOT)}")


def main():
    """Tessellate the shared assembly once and validate both models before installing them."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--step", type=Path, default=STEP, help="Original vendor STEP assembly.")
    args = parser.parse_args()
    if not args.step.is_file():
        parser.error(f"Missing STEP assembly: {args.step}")
    gripper = yaml.safe_load((OUTPUT / "config.yaml").read_text(encoding="utf-8"))
    camera = yaml.safe_load((SENSOR / "config.yaml").read_text(encoding="utf-8"))
    groups = read_assembly(args.step)
    with (TemporaryDirectory(dir=OUTPUT, prefix=".build-") as tool_tmp,
          TemporaryDirectory(dir=SENSOR, prefix=".build-") as sensor_tmp):
        build_gripper(groups, gripper, Path(tool_tmp))
        build_camera(groups["camera"], camera, Path(sensor_tmp))
        publish(Path(sensor_tmp), SENSOR, "camera.xml")
        publish(Path(tool_tmp), OUTPUT, "tool.xml")


if __name__ == "__main__":
    main()
