#!/usr/bin/env python3
"""Build a pinned MVSim-SLAM-Bench scene and its reference routes for D1 Max."""

import argparse
import hashlib
import math
from pathlib import Path
from urllib.request import urlopen
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


ROOT = Path(__file__).resolve().parents[2]
SCENES = ROOT / "sim/scenes/d1_max_slam/MVSim-SLAM-Bench"
REVISION = "00aaba5fafc71ca8ab4148a8e728ef4185bc7fee"
UPSTREAM = f"https://raw.githubusercontent.com/MOLAorg/mvsim_lio_benchmark/{REVISION}"
DATASET_URL = "https://huggingface.co/datasets/MOLAorg/MVSim-SLAM-Bench/resolve/v3.2"
WORLD_DIGESTS = {
    "office": "c7aa6a9beda5faef0c061f2f8955681fbe00b570cefb0c5411f23b1fc9ff1841",
    "stairwell": "2facb894dc88c15a3c82cdf2dedd5b7fd391bf3d3a134d49974c50acb0e80bdb",
}
ROUTE_DIGESTS = {
    "office": {
        "spins": "b9a97efc6da6adf73cd3f2ca10fa84070edd145a1ab031591c94fd668abf8b41",
        "walk": "a0b54b4422898b1d168dc5a78a4dc47633090d487bcd6f36a5543ddf6e55f000",
    },
    "stairwell": {
        "dog_floors": "55b0439a910e0eafc3b66fa03b5ba04b632175abedf26d6a8d4725c5818eb11f",
    },
}
BLOCK_NS = "urn:mvsim:block"


def download(url):
    """Read a file from a pinned upstream release or repository revision."""
    with urlopen(url, timeout=30) as response:
        return response.read()


def numbers(values):
    """Format an MJCF vector with meter-level values at their source precision."""
    return " ".join(f"{value:.12g}" for value in values)


def color(value):
    """Convert an upstream RGB hex string to opaque MJCF RGBA."""
    value = value.removeprefix("#")
    return numbers([*(int(value[i:i+2], 16) / 255 for i in (0, 2, 4)), 1])


def add_geom(world, kind, position, size, rgba, rotation=None):
    """Append a static, ray-visible MuJoCo geom in the world frame."""
    # Reserve the name's attribute order so the shared builder reproduces the
    # original office XML byte for byte. Assign scene-specific names at the end.
    geom = ET.SubElement(
        world, "geom", type=kind, pos=numbers(position), size=numbers(size),
        name="", group="0", rgba=rgba,
    )
    if rotation is not None:
        geom.set("quat", numbers(rotation))


def add_wall(world, element):
    """Convert an axis-aligned MVSim wall into solids around its door and window openings."""
    x0, y0, x1, y1, base, height, thickness = (
        float(element.findtext(key)) for key in ("x0", "y0", "x1", "y1", "z", "height", "thickness")
    )
    dx, dy = x1 - x0, y1 - y0
    if (dx == 0) == (dy == 0):
        raise ValueError("Expected a nonempty, axis-aligned MVSim wall.")
    length = math.hypot(dx, dy)
    openings = []
    for opening in element:
        if opening.tag in ("door", "window"):
            center = float(opening.attrib["position"]) * length
            half_width = float(opening.attrib["width"]) / 2
            openings.append((center - half_width, center + half_width,
                             float(opening.attrib["z_min"]), float(opening.attrib["z_max"])))
    horizontal = sorted({0, length} | {x for a, b, _, _ in openings for x in (a, b) if 0 < x < length})
    vertical = sorted({0, height} | {z for _, _, a, b in openings for z in (a, b) if 0 < z < height})
    rgba = color(element.findtext("color"))
    for lo, hi in zip(horizontal, horizontal[1:]):
        for bottom, top in zip(vertical, vertical[1:]):
            mid, z = (lo + hi) / 2, (bottom + top) / 2
            if any(a < mid < b and c < z < d for a, b, c, d in openings):
                continue
            add_geom(world, "box", (x0 + dx * mid / length, y0 + dy * mid / length, base + z),
                     ((hi - lo if dx else thickness) / 2, (hi - lo if dy else thickness) / 2,
                      (top - bottom) / 2), rgba)


def add_horizontal_plane(world, element):
    """Keep a finite floor or ceiling's facing surface at its published elevation."""
    x0, x1, y0, y1, z = (float(element.findtext(key)) for key in ("x_min", "x_max", "y_min", "y_max", "z"))
    half_thickness = 0.002
    offset = -half_thickness if z == 0 else half_thickness
    add_geom(world, "box", ((x0 + x1) / 2, (y0 + y1) / 2, z + offset),
             ((x1 - x0) / 2, (y1 - y0) / 2, half_thickness), color(element.findtext("color")))


def add_block(world, block, definition):
    """Append a static block with its center expressed in the MuJoCo world frame.

    MVSim poses locate a box corner, a cylinder's bottom center, or a sphere's
    center. Rotate each local offset before translating it into world coordinates.
    """
    geometry = definition.find("geometry")
    if geometry is None and definition.findtext("intangible") == "true":
        return
    if geometry is None or definition.findtext("static") != "true":
        raise ValueError(f"Expected a static MVSim primitive for {block.attrib['class']}.")
    kind = geometry.attrib["type"]
    position = np.fromstring(block.findtext("init_pose3d"), sep=" ")
    origin, yaw_pitch_roll = position[:3], position[3:]
    rotation = np.empty(4)
    mujoco.mju_euler2Quat(rotation, np.deg2rad(yaw_pitch_roll[::-1]), "XYZ")
    if kind == "box":
        size = tuple(float(geometry.attrib[f"l{axis}"]) / 2 for axis in "xyz")
        # MVSim specifies a box by its local minimum corner, MuJoCo by its center.
        local_center = np.asarray(size)
    elif kind == "cylinder":
        size = (float(geometry.attrib["radius"]), float(geometry.attrib["length"]) / 2)
        local_center = np.array([0.0, 0.0, size[1]])
    elif kind == "sphere":
        size = (float(geometry.attrib["radius"]),)
        local_center = np.zeros(3)
    else:
        raise ValueError(f"Unsupported MVSim primitive: {kind}.")
    offset = np.empty(3)
    mujoco.mju_rotVecQuat(offset, local_center, rotation)
    add_geom(world, kind, origin + offset, size, color(definition.findtext("color")), rotation)


def build_scene(name, source):
    """Convert ray-visible MVSim geometry, preserving the source heights on all floors."""
    # MVSim uses block:class without declaring an XML namespace.
    xml = source.decode("utf-8").replace("<mvsim_world", f'<mvsim_world xmlns:block="{BLOCK_NS}"', 1)
    original = ET.fromstring(xml)
    scene = ET.Element("mujoco", model=f"mvsim_slam_bench_{name}")
    scene.append(ET.Comment(f"MVSim-SLAM-Bench {name}, revision {REVISION}. See SOURCE_LICENSE.txt."))
    world = ET.SubElement(scene, "worldbody")
    for element in original.findall("element"):
        kind = element.attrib["class"]
        if kind == "vertical_plane":
            add_wall(world, element)
        elif kind == "horizontal_plane":
            add_horizontal_plane(world, element)
        else:
            raise ValueError(f"Unsupported MVSim world element: {kind}.")
    definitions = {item.attrib["name"]: item for item in original.findall(f"{{{BLOCK_NS}}}class")}
    for block in original.findall("block"):
        add_block(world, block, definitions[block.attrib["class"]])
    for index, geom in enumerate(world):
        geom.set("name", f"{name}_{index:04d}")
    ET.indent(scene, space="  ")
    return scene


def main(argv=None):
    """Verify pinned inputs before writing the MJCF, TUM routes and upstream licenses."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", choices=WORLD_DIGESTS)
    parser.add_argument("--world", type=Path, help="Use a local copy of the pinned MVSim world XML.")
    parser.add_argument("--output-dir", type=Path, help="Directory for the generated assets.")
    args = parser.parse_args(argv)
    name = args.scene
    destination = args.output_dir or SCENES / name
    source = args.world.read_bytes() if args.world else download(f"{UPSTREAM}/worlds/{name}/world.xml")
    if hashlib.sha256(source).hexdigest() != WORLD_DIGESTS[name]:
        parser.error(f"The {name} source checksum does not match the pinned upstream revision.")
    trajectories = {}
    for route, digest in ROUTE_DIGESTS[name].items():
        # Geometry-only rebuilds can reuse the exact pinned trajectory files.
        existing = destination / f"{route}.gt_200hz.tum"
        if existing.is_file() and hashlib.sha256(existing.read_bytes()).hexdigest() == digest:
            continue
        trajectory = download(f"{DATASET_URL}/{name}/{route}/gt_200hz.tum")
        if hashlib.sha256(trajectory).hexdigest() != digest:
            parser.error(f"The {name}/{route} ground truth checksum does not match release v3.2.")
        trajectories[existing] = trajectory
    scene = build_scene(name, source)
    model = mujoco.MjModel.from_xml_string(ET.tostring(scene, encoding="unicode"))
    license_text = download(f"{UPSTREAM}/LICENSE")
    data_license = download(f"{UPSTREAM}/DATA_LICENSE.md")
    destination.mkdir(parents=True, exist_ok=True)
    (destination / "SOURCE_LICENSE.txt").write_bytes(license_text)
    (destination / "DATA_LICENSE.md").write_bytes(data_license)
    for path, trajectory in trajectories.items():
        path.write_bytes(trajectory)
    path = destination / "scene.xml"
    ET.ElementTree(scene).write(path, encoding="utf-8", xml_declaration=True)
    print(f"Generated {path} with {model.ngeom} static geoms.")
    print(f"Available {name} routes: {', '.join(ROUTE_DIGESTS[name])}.")


if __name__ == "__main__":
    main()
