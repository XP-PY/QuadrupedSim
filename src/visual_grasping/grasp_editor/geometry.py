"""Offline metric CAD sampling, opening checks and TCP proposals."""

from functools import lru_cache
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import trimesh
import yaml

from visual_grasping.configuration import TABLETOP_DIR
from visual_grasping.evaluation.protocol import mesh_key
from visual_grasping.interfaces import GraspCandidate
from visual_grasping.perception.grasp_generation.graspgenx import GraspGenX
from visual_grasping.perception.grasp_generation.preset import tcp_pose
from visual_grasping.perception.target_tracking.foundationpose import load_mesh
from visual_grasping.tool_geometry import gripper_id, pad_center, tool_dimensions

from .tool_assembly import ToolAssembly


TABLE = TABLETOP_DIR / "multi_object.xml"
CONFIG = Path("src/visual_grasping/config")
MESHES = yaml.safe_load((CONFIG / "wrist_tracking.yaml").read_text())["foundationpose"]["meshes"]
CATALOG = {"cube": TABLE, "bottle": TABLE, "meat_can": TABLETOP_DIR / "tracking_ycb.xml",
           "mustard": TABLETOP_DIR / "tracking_ycb.xml"}
# Registration and manual review must use exactly the same centered CAD frame.
for manifest in sorted(Path("sim/objects").glob("*/manifest.yaml")):
    for asset in yaml.safe_load(manifest.read_text(encoding="utf-8"))["objects"]:
        cad = manifest.parent / asset / "meshes/cad.stl"
        if cad.is_file():
            key = mesh_key(manifest.parent.name, asset)
            CATALOG[key] = cad
            MESHES[key] = {"path": str(cad)}
SCENE = ET.parse(TABLE).getroot()
TOOL = tool_dimensions(SCENE)
TOOL_ID = gripper_id(TOOL)
ASSEMBLY = ToolAssembly(SCENE, TABLE.parent, TOOL) if TOOL.get("link_radius_m") else None


@lru_cache(maxsize=6)
def model(key, directory):
    """Load stock geometry in the exact FoundationPose frame or a metric imported mesh."""
    if key in CATALOG:
        return load_mesh(MESHES[key], CATALOG[key])
    mesh = trimesh.load(directory / (key + ".stl"), force="mesh")
    mesh.visual.vertex_colors = [74, 144, 185, 255]
    return mesh


def boxes(opening):
    """Return the palm and both finger boxes in the contact TCP frame."""
    center = pad_center(TOOL, opening) - TOOL["mount_tcp_m"]
    size = np.array([TOOL["finger_width_m"], TOOL["finger_span_m"], TOOL["finger_depth_m"]])
    yield TOOL["palm_center_m"] - TOOL["mount_tcp_m"], TOOL["palm_size_m"]
    for sign in (-1, 1):
        yield center + [sign * (opening + size[0]) / 2, 0, 0], size


class Clearance:
    """Test the swept volume of the open jaws during linear insertion against the CAD."""

    def __init__(self, mesh):
        """Build a private FCL acceleration structure for this request."""
        self.manager = trimesh.collision.CollisionManager()
        self.manager.add_object("target", mesh)

    def blocked(self, row):
        """Sweep each box from pregrasp to contact along local +Z without changing opening."""
        pose = tcp_pose(row, TOOL)
        length = row["approach_m"]
        if ASSEMBLY is not None:
            return any(self.manager.in_collision_single(sweep, transform=pose)
                       for sweep in ASSEMBLY.sweeps(row["opening_m"], length))
        for center, size in boxes(row["opening_m"]):
            sweep = trimesh.creation.box(extents=size + [0, 0, length])
            transform = pose.copy()
            transform[:3, 3] += pose[:3, :3] @ (center - [0, 0, length / 2])
            if self.manager.in_collision_single(sweep, transform=transform):
                return True
        return False


def axes_candidates(mesh):
    """Offer deterministic axial grasps using the CAD frame and its bounding box."""
    center = mesh.bounds.mean(axis=0)
    for axis in np.eye(3)[::-1]:
        for approach in (-axis, axis):
            for closing in np.eye(3):
                if np.dot(approach, closing):
                    continue
                if mesh.extents @ closing >= TOOL["max_gap_m"]:
                    continue
                pose = np.eye(4)
                pose[:3, :3] = np.column_stack([closing, np.cross(approach, closing), approach])
                # Keep the tips just inside the far face for stock tabletop objects.
                depth = TOOL["finger_depth_m"] / 2 + (
                    TOOL["finger_sweep_center_m"][2] - TOOL["mount_tcp_m"][2])
                inset = max(0.0, depth + 0.005 - mesh.extents @ axis / 2)
                pose[:3, 3] = center - inset * approach
                yield GraspCandidate(pose, "object", 0, 1.0, source="axes")


def propose(mesh, algorithm, count, port):
    """Generate object-frame TCP poses and suppress nearby poses of similar orientation."""
    if algorithm == "graspgenx":
        points, _ = trimesh.sample.sample_surface(mesh, 12000, seed=42)
        client = GraspGenX({"graspgenx_port": port, "graspgenx_samples": count,
                           "max_candidates": count}, TOOL)
        candidates = client.generate_points(points, "object", 0)
    else:
        candidates = list(axes_candidates(mesh))
    clearance = Clearance(mesh)
    rows = []
    poses = []
    for candidate in candidates:
        pose = candidate.pose
        if not np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-4):
            continue
        if np.linalg.det(pose[:3, :3]) <= 0:
            continue
        if any(np.linalg.norm(pose[:3, 3] - other[:3, 3]) < 0.003
               and np.trace(pose[:3, :3].T @ other[:3, :3]) > 1 + 2 * np.cos(np.deg2rad(10))
               for other in poses):
            continue
        row = dict(position_m=pose[:3, 3].tolist(),
                   quaternion_xyzw=Rotation.from_matrix(pose[:3, :3]).as_quat().tolist(),
                   score=candidate.score, opening_m=float(TOOL["max_gap_m"]), approach_m=0.07,
                   source=algorithm)
        row["blocked"] = clearance.blocked(row)
        rows.append(row)
        poses.append(pose)
    return sorted(rows, key=lambda row: row["blocked"])
