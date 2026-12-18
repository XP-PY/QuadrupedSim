#!/usr/bin/env python3
"""Fetch pinned assets and build movable, body-centered MJCF and registration meshes."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from http.client import IncompleteRead
import json
import os
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
import time
import urllib.request
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import trimesh
import yaml


ROOT = Path(__file__).resolve().parents[2]
OBJECTS = ROOT / "sim/objects"
CACHE = Path(os.environ.get("SHARED_ROOT", ROOT.parent)) / ".cache/quadrupedsim/objects"
SOURCES = ("robosuite", "google_scanned_objects")


def fetch(base, url, name):
    """Cache one upstream file atomically, retrying interrupted transfers."""
    path = base / name
    if path.is_file() and path.stat().st_size:
        return path
    path.parent.mkdir(parents=True, exist_ok=True)
    for attempt in range(5):
        try:
            with urllib.request.urlopen(url + "/" + name, timeout=60) as response:
                data = response.read()
            if not data:
                raise OSError(f"Empty download for {name}")
            with TemporaryDirectory(dir=path.parent) as tmp:
                staged = Path(tmp) / "asset"
                staged.write_bytes(data)
                staged.replace(path)
            return path
        except (OSError, IncompleteRead):
            if attempt == 4:
                raise
            time.sleep(2**attempt)


def sources(base, url, spec, key, pool):
    """Download only the meshes and textures declared by a pinned object XML."""
    name = "models/" + spec["model"] + "/model.xml" if "model" in spec else "objects/" + key + ".xml"
    path = fetch(base, url, name)
    root = ET.parse(path).getroot()
    files = {}
    for element in root.findall("asset/*[@file]"):
        local = (path.parent / element.get("file")).resolve()
        relative = local.relative_to(base).as_posix()
        files[relative] = pool.submit(fetch, base, url, relative)
    digest = sha256()
    for relative in sorted([name, *files]):
        file = path if relative == name else files[relative].result()
        digest.update(relative.encode() + b"\0" + sha256(file.read_bytes()).digest())
    if digest.hexdigest() != spec["sha256"]:
        raise ValueError(f"Asset checksum mismatch for {key}. Check cached files under {base}.")
    return path, root


def vertices(model, data, geom):
    """Return the compiled mesh in the original object frame, including MJCF scale."""
    index = model.geom_dataid[geom]
    start = model.mesh_vertadr[index]
    points = model.mesh_vert[start:start + model.mesh_vertnum[index]]
    return points @ data.geom_xmat[geom].reshape(3, 3).T + data.geom_xpos[geom]


def prepare_uv(path, destination):
    """Extract the visual mesh in body coordinates and verify it against every STL triangle.

    MuJoCo stores top-origin texture coordinates. FoundationPose expects OBJ
    coordinates and flips V during upload. Keep independent UV seam vertices
    in both treatments, including the uniform gray control.
    """
    model = mujoco.MjModel.from_xml_path(str(path / "model.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    mesh = model.geom_dataid[0]
    if model.mesh_texcoordnum[mesh] == 0:
        return False
    if model.ntex != 1 or model.tex_nchannel[0] != 3:
        raise ValueError(f"Expected one RGB texture for {path}.")
    start = model.mesh_faceadr[mesh]
    faces = slice(start, start + model.mesh_facenum[mesh])
    vi, ti = model.mesh_face[faces], model.mesh_facetexcoord[faces]
    if np.any(ti < 0):
        raise ValueError(f"Incomplete UV map for {path}.")
    # Pair each position with its texture index, including split OBJ seams.
    pairs, indices = np.unique(np.c_[vi.ravel(), ti.ravel()], axis=0, return_inverse=True)
    xyz = model.mesh_vert[model.mesh_vertadr[mesh] + pairs[:, 0]]
    vertices = xyz @ data.geom_xmat[0].reshape(3, 3).T + data.geom_xpos[0] - data.xpos[model.geom_bodyid[0]]
    indices = indices.reshape(vi.shape)
    stl = trimesh.load(path / "meshes/cad.stl", force="mesh")
    np.testing.assert_allclose(vertices[indices], stl.triangles, atol=1e-7, rtol=0)
    uv = model.mesh_texcoord[model.mesh_texcoordadr[mesh] + pairs[:, 1]].copy()
    uv[:, 1] = 1.0 - uv[:, 1]
    rgb = model.tex_data.reshape(model.tex_height[0], model.tex_width[0], 3)
    np.savez_compressed(destination, vertices=vertices, faces=indices, uv=uv, rgb=rgb,
             gray=stl.visual.vertex_colors[0, :3])
    return True


def convert(path, xml, dst, key, spec):
    """Center one object and retain the upstream visual geometry and convex pieces."""
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    visual = vertices(model, data, 0)
    center = (visual.min(0) + visual.max(0)) / 2
    low = min(vertices(model, data, i)[:, 2].min() for i in range(model.ngeom)
              if model.geom_contype[i])
    height = float(center[2] - low)
    mesh_id = model.geom_dataid[0]
    first = model.mesh_faceadr[mesh_id]
    faces = model.mesh_face[first:first + model.mesh_facenum[mesh_id]]
    cad = trimesh.Trimesh(visual - center, faces, process=False)
    (dst / "meshes").mkdir()
    (dst / "textures").mkdir()
    cad.export(dst / "meshes/cad.stl")
    root = ET.Element("mujoco", model=key)
    ET.SubElement(root, "compiler", angle="radian")
    asset = xml.find("asset")
    root.append(asset)
    for item in asset.findall("*[@file]"):
        src = path.parent / item.get("file")
        target = Path("textures" if item.tag == "texture" else "meshes") / src.name
        shutil.copyfile(src, dst / target)
        item.set("file", target.as_posix())
    world = ET.SubElement(root, "worldbody")
    body = ET.SubElement(world, "body", name=key, pos=f"0 0 {height + .001:.12g}")
    ET.SubElement(body, "freejoint", name=key + "_free")
    for i, geom in enumerate(xml.findall(".//geom")):
        offset = np.fromstring(geom.get("pos", "0 0 0"), sep=" ") - center
        geom.set("pos", " ".join(f"{v:.12g}" for v in offset))
        geom.set("name", f"{key}_{i}")
        if "model" in spec:
            # GSO supplies convex partitions but no measured mass. Only the
            # contact meshes contribute to inertia and only the scan is drawn.
            if i == 0:
                geom.set("mass", "0")
            else:
                geom.set("density", "250")
                geom.set("rgba", "0 0 0 0")
        body.append(geom)
    ET.indent(root)
    ET.ElementTree(root).write(dst / "model.xml", encoding="utf-8", xml_declaration=True)
    compiled = mujoco.MjModel.from_xml_path(str(dst / "model.xml"))
    if compiled.njnt != 1 or compiled.body_mass[1] <= 0:
        raise ValueError(f"Invalid free body for {key}.")
    has_uv = prepare_uv(dst, dst / "meshes/cad_uv.npz")
    metadata = {"cad_uv": has_uv, "key": key, "sha256": spec["sha256"], "size_m": np.ptp(visual, axis=0).tolist(),
                "mass_kg": float(compiled.body_mass[1]), "support_height_m": height}
    (dst / "metadata.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    print(f"Validated {key} ({compiled.nmesh} meshes, {compiled.body_mass[1]:.3f} kg)", flush=True)


def prepare_arena(base, url, folder, manifest, pool):
    """Install the pinned BinsArena XML and its complete texture dependency set."""
    arena = fetch(base, url, "arenas/bins_arena.xml")
    if sha256(arena.read_bytes()).hexdigest() != manifest["arena_sha256"]:
        raise ValueError("The robosuite bins arena failed verification.")
    textures = manifest["arena_textures"]
    references = {item.get("file") for item in ET.parse(arena).findall("asset/texture[@file]")}
    if references != {"../textures/" + name for name in textures}:
        raise ValueError("The robosuite arena texture manifest does not match the XML.")
    downloads = {name: pool.submit(fetch, base, url, "textures/" + name) for name in textures}
    for name, task in downloads.items():
        if sha256(task.result().read_bytes()).hexdigest() != textures[name]:
            raise ValueError(f"Invalid arena texture {name}. Check cached files under {base}.")
    # Preserve upstream file paths so the arena remains loadable in isolation.
    for path in [arena, *(task.result() for task in downloads.values())]:
        target = folder / path.relative_to(base)
        target.parent.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(path, target)


def prepare(source, cache, pool):
    """Install a collection from verified sources, preserving the manifest."""
    folder = OBJECTS / source
    manifest = yaml.safe_load((folder / "manifest.yaml").read_text(encoding="utf-8"))
    revision = manifest["revision"]
    base = (cache / source / revision).resolve()
    url = f"https://raw.githubusercontent.com/{manifest['repository']}/{revision}"
    if source == "robosuite":
        url += "/robosuite/models/assets"
        prepare_arena(base, url, folder, manifest, pool)
    for key, spec in manifest["objects"].items():
        path, root = sources(base, url, spec, key, pool)
        with TemporaryDirectory(dir=folder, prefix=".prepare-") as tmp:
            staging = Path(tmp)
            convert(path, root, staging, key, spec)
            dest = folder / key
            for file in staging.rglob("*"):
                if file.is_file():
                    target = dest / file.relative_to(staging)
                    target.parent.mkdir(parents=True, exist_ok=True)
                    file.replace(target)


def main():
    """Prepare one collection or all phase-one assets using the shared cache."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", choices=SOURCES, help="Limit downloads to one collection.")
    parser.add_argument("--cache", type=Path, default=CACHE, help="Raw asset cache directory.")
    args = parser.parse_args()
    with ThreadPoolExecutor(max_workers=6) as pool:
        for source in ([args.source] if args.source else SOURCES):
            prepare(source, args.cache, pool)


if __name__ == "__main__":
    main()
