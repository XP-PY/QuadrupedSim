"""Compose the pinned robosuite BinsArena with the Nova 5 in the arm base frame."""

from hashlib import sha256
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from scripts.nova5_tabletop.build_scene import ROOT, add_box, vector


ARENA = ROOT / "sim/objects/robosuite/arenas/bins_arena.xml"


def verified_file(path, digest):
    """Check installed arena files before using them for rendering or collision."""
    if not path.is_file() or sha256(path.read_bytes()).hexdigest() != digest:
        raise ValueError(f"Missing or stale {path}. Run python scripts/objects/prepare.py --source robosuite.")


def add_arena(root, destination, config, manifest):
    """Attach the complete upstream world under one fixed translation.

    Args:
        root: Nova 5 MJCF with no workbench or room.
        destination: Final XML path for rebasing texture references.
        config: Base location and observation pose in the scene configuration.
        manifest: Pinned XML and texture digests from the robosuite collection.
    """
    verified_file(ARENA, manifest["arena_sha256"])
    source = ET.parse(ARENA)
    for texture in source.findall("asset/texture[@file]"):
        path = (ARENA.parent / texture.get("file")).resolve()
        verified_file(path, manifest["arena_textures"][path.name])
        texture.set("file", Path(os.path.relpath(path, destination.parent)).as_posix())
    root.find("asset").extend(source.find("asset"))

    world = root.find("worldbody")
    base_xy = np.asarray(config["base_xy_m"], dtype=float)
    if base_xy.shape != (2,) or not np.isfinite(base_xy).all():
        raise ValueError("Expected a finite Nova 5 base XY in the robosuite frame.")
    # The support is the upper face of each box bottom, not the body origin.
    floors = []
    for index in (1, 2):
        body = source.find(f"worldbody/body[@name='bin{index}']")
        floor = body.find("geom[@group='0'][@pos='0 0 0']")
        center = np.fromstring(body.get("pos"), sep=" ")
        center[2] += float(floor.get("size").split()[2])
        floors.append(center)
        # Each contact box has a coincident textured visual in group 1.
        for geom in body.findall("geom[@group='0']"):
            geom.set("rgba", "0 0 0 0")
    if not np.isclose(floors[0][2], floors[1][2]):
        raise ValueError("Both bins must share the same support plane.")
    base = np.r_[base_xy, floors[0][2]]
    arena = ET.SubElement(world, "body", name="robosuite_arena", pos=vector(-base))
    arena.extend(source.find("worldbody"))

    # The fixed arm sits on its own column beside the two freestanding bins.
    add_box(world, "tabletop", (0, 0, -base[2] / 2), (0.2, 0.2, base[2]), (0.32, 0.34, 0.36, 1))
    # PickPlace uses table_full_size[:2] / 4 for zone centers, in object ID order.
    quarter = np.array([0.39, 0.49]) / 4
    for zone, direction in enumerate(((-1, -1), (1, -1), (-1, 1), (1, 1))):
        xy = floors[1][:2] - base_xy + quarter * direction
        add_box(world, f"placement_marker_{zone}", (*xy, 0), (0.001, 0.001, 0.001),
                (0, 0, 0, 0), contype="0", conaffinity="0")
