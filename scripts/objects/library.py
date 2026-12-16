"""Compose prepared MJCF objects without leaking names between instances."""

import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from scripts.nova5_tabletop.build_scene import ROOT, vector


def add_instance(root, destination, folder, name, pose, digest):
    """Place a prepared asset and namespace all mesh, texture and material references.

    Args:
        root: Scene MJCF with a worldbody and an asset section.
        destination: Future XML path used to rebase mesh and texture files.
        folder: Asset path relative to sim/objects.
        name: Unique free-body ID in the current layout.
        pose: Table X and Y in meters followed by yaw in degrees.
        digest: Expected source hash from the collection manifest.
    """
    directory = ROOT / "sim/objects" / folder
    path = directory / "model.xml"
    if not path.is_file():
        raise FileNotFoundError(f"Missing {path}. Run python scripts/objects/prepare.py first.")
    meta = json.loads((directory / "metadata.json").read_text(encoding="utf-8"))
    if meta["sha256"] != digest:
        raise ValueError(f"Asset {folder} is stale. Rebuild it with scripts/objects/prepare.py.")
    model = ET.parse(path)
    body = model.find("worldbody/body")
    body.set("name", name)
    body.find("freejoint").set("name", name + "_free")
    body.set("pos", vector((*pose[:2], float(body.get("pos").split()[2]))))
    angle = np.deg2rad(pose[2]) / 2
    body.set("quat", vector((np.cos(angle), 0, 0, np.sin(angle))))
    for item in [*model.find("asset"), *body.findall("geom")]:
        for attr in ("name", "material", "texture", "mesh"):
            if attr in item.attrib:
                item.set(attr, name + "_" + item.get(attr))
        if "file" in item.attrib:
            relative = os.path.relpath(directory / item.get("file"), destination.parent)
            item.set("file", Path(relative).as_posix())
    root.find("asset").extend(model.find("asset"))
    root.find("worldbody").append(body)
