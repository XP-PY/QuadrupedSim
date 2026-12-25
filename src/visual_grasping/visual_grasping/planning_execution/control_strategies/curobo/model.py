"""Build an approach-only cuRobo model from the live MoveIt robot description."""

import hashlib
import json
from pathlib import Path
from urllib.parse import unquote
import xml.etree.ElementTree as ET

import numpy as np
import torch
import trimesh
import yourdfpy
from curobo.robot_builder import RobotBuilder


def open_tool_urdf(description, folder):
    """Freeze the fully open CTAG and camera boxes at the URDF zero configuration.

    Args:
        description: MoveIt URDF XML, including the installed tool.
        folder: Private directory for the generated URDF and tool mesh.

    Returns:
        Path to a six-axis Nova 5 URDF with a fixed tool collision link.
    """
    robot = ET.fromstring(description)
    for item in robot.findall("ros2_control"):
        robot.remove(item)
    for item in robot.iter("mesh"):
        item.set("filename", unquote(item.get("filename").removeprefix("file://")))
    raw = folder / "installed.urdf"
    ET.ElementTree(robot).write(raw)
    source = yourdfpy.URDF.load(str(raw), load_meshes=False)
    arm = {"dummy_link", "base_link", *(f"Link{i}" for i in range(1, 7))}
    boxes = []
    for joint in robot.findall("joint"):
        if joint.find("child").get("link") not in arm:
            robot.remove(joint)
        elif joint.get("type") == "revolute":
            # cuRobo 0.9 checks axis components against exactly 1.0.
            axis = joint.find("axis")
            if not np.allclose(np.fromstring(axis.get("xyz"), sep=" "), [0., 0., 1.], atol=1e-10):
                raise ValueError("Unexpected Nova 5 joint axis.")
            axis.set("xyz", "0 0 1")
    for link in robot.findall("link"):
        name = link.get("name")
        if name in arm:
            continue
        robot.remove(link)
        for collision in link.findall("collision"):
            box = collision.find("geometry/box")
            if box is None:
                raise ValueError(f"Expected a tool collision box on {name}.")
            origin = collision.find("origin")
            local = np.eye(4)
            if origin is not None:
                local = trimesh.transformations.euler_matrix(*map(float, origin.get("rpy", "0 0 0").split()))
                local[:3, 3] = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
            boxes.append(trimesh.creation.box(
                extents=np.fromstring(box.get("size"), sep=" "),
                transform=source.get_transform(name, "Link6") @ local,
            ))
    if not boxes:
        raise ValueError("No open gripper collision geometry found.")
    mesh = folder / "open.stl"
    trimesh.util.concatenate(boxes).export(mesh)
    tool = ET.SubElement(robot, "link", name="open_tool")
    for tag in ("visual", "collision"):
        geometry = ET.SubElement(ET.SubElement(tool, tag), "geometry")
        ET.SubElement(geometry, "mesh", filename=str(mesh))
    joint = ET.SubElement(robot, "joint", name="tool", type="fixed")
    ET.SubElement(joint, "parent", link="Link6")
    ET.SubElement(joint, "child", link="open_tool")
    ET.SubElement(joint, "origin", xyz="0 0 0", rpy="0 0 0")
    result = folder / "nova.urdf"
    ET.ElementTree(robot).write(result)
    return result


def robot_config(request, folder, cache):
    """Cache MorphIt spheres by model content and reuse MoveIt's disabled pairs."""
    urdf = open_tool_urdf(request["urdf"], folder)
    digest = hashlib.sha256(urdf.read_bytes().replace(str(folder).encode(), b"."))
    for item in ET.parse(urdf).iterfind("link/collision/geometry/mesh"):
        digest.update(Path(item.get("filename")).read_bytes())
    cache.mkdir(parents=True, exist_ok=True)
    file = cache / f"nova5-v2-{digest.hexdigest()}.json"
    if not file.exists():
        np.random.seed(42)
        torch.manual_seed(42)
        builder = RobotBuilder(str(urdf), str(folder), tool_frames=["Link6"])
        spheres = builder.fit_collision_spheres(clip_links={"base_link": ("z", 0.0)})
        # A low-density fit can bridge the empty gap between the wrist camera
        # and the gripper base, producing a false contact with Link5.
        spheres["open_tool"] = builder.refit_link_spheres(
            "open_tool", num_spheres=54, protrusion_weight=100.,
        )
        if set(spheres) != {"base_link", "open_tool", *(f"Link{i}" for i in range(1, 7))}:
            raise ValueError("Incomplete cuRobo collision model.")
        pending = cache / f"{file.stem}-{folder.name}.tmp"
        pending.write_text(json.dumps(spheres))
        pending.replace(file)
    spheres = json.loads(file.read_text())
    ignore = {"Link6": ["open_tool"]}
    for pair in ET.fromstring(request["srdf"]).findall("disable_collisions"):
        a, b = pair.get("link1"), pair.get("link2")
        if a in spheres and b in spheres:
            ignore.setdefault(a, []).append(b)
    names = request["names"]
    cspace = dict(joint_names=names, default_joint_position=request["q"], max_acceleration=10.,
                  max_jerk=500., null_space_weight=[1.] * 6, cspace_distance_weight=[1.] * 6)
    return {"robot_cfg": {"kinematics": dict(
        urdf_path=str(urdf), asset_root_path=str(folder), base_link="dummy_link",
        tool_frames=["Link6"], collision_spheres=spheres, collision_link_names=list(spheres),
        self_collision_ignore=ignore, self_collision_buffer={k: 0. for k in spheres}, cspace=cspace,
    )}}
