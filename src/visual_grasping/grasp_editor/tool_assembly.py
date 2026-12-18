"""Share the articulated MJCF tool between the CAD preview and FCL checks."""

from functools import cached_property, lru_cache
from hashlib import sha256

import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

from visual_grasping.tool_geometry import numbers, position_for_gap


class ToolAssembly:
    """Read the generated CTAG2F120D link frames, meshes and contact boxes."""

    def __init__(self, scene, directory, tool):
        """Index only the two tool subtrees attached to the Nova 5 flange.

        Args:
            scene: Parsed root of the assembled tabletop MJCF.
            directory: Base directory for the MJCF mesh paths.
            tool: Metric TCP and linkage parameters from the same scene.
        """
        self.tool = tool
        self.frames = []
        self.meshes = []
        self.boxes = []
        assets = {item.get("name"): directory / item.get("file") for item in scene.findall("asset/mesh")}
        master = scene.find("actuator/position[@name='gripper_close']").get("joint")
        coefficients = {item.get("joint1"): numbers(item, "polycoef", "0 1 0 0 0")
                        for item in scene.findall("equality/joint") if item.get("joint2") == master}
        coefficients[master] = np.array([0., 1.])

        def add(body, parent):
            """Keep MJCF parent order so all poses can be evaluated in one pass."""
            name = body.get("name")
            local = np.eye(4)
            # Meshes and collision boxes share the body's mounting rotation.
            local[:3, :3] = Rotation.from_euler("XYZ", numbers(body, "euler", "0 0 0")).as_matrix()
            local[:3, 3] = numbers(body, "pos", "0 0 0")
            if parent == "world":
                local[:3, 3] -= tool["flange_to_tcp_m"]
            joint = body.find("joint")
            drive = {}
            if joint is not None:
                drive = {"axis": numbers(joint, "axis", "0 0 1").tolist(),
                         "polycoef": coefficients[joint.get("name")].tolist()}
            self.frames.append((name, parent, local, drive))
            for geom in body.findall("geom"):
                # The adjustable camera bracket moves within the gripper link.
                frame = np.eye(4)
                frame[:3, 3] = numbers(geom, "pos", "0 0 0")
                angles = numbers(geom, "euler", "0 0 0")
                frame[:3, :3] = Rotation.from_euler("XYZ", angles).as_matrix()
                if geom.get("type") == "mesh":
                    self.meshes.append((name, geom.get("name"), frame, assets[geom.get("mesh")],
                                        numbers(geom, "rgba", "1 1 1 1").tolist()))
                elif geom.get("type") == "box":
                    self.boxes.append((name, frame, 2 * numbers(geom, "size", "")))
            for child in body.findall("body"):
                add(child, name)

        flange = scene.find(".//body[@name='Link6']")
        for name in ("gripper_mount", "wrist_camera_mount"):
            add(flange.find(f"body[@name='{name}']"), "world")

    @cached_property
    def glb(self):
        """Export link-local CAD once, with joint axes and polynomials in glTF extras."""
        scene = trimesh.Scene()
        for name, parent, local, drive in self.frames:
            scene.graph.update(frame_to=name, frame_from=parent, matrix=local, metadata=drive)
        for parent, name, frame, path, rgba in self.meshes:
            mesh = trimesh.load_mesh(path).smooth_shaded
            scene.add_geometry(mesh, node_name=name, geom_name=name, parent_node_name=parent, transform=frame,
                               metadata={"rgba": rgba})
        return scene.export(file_type="glb", include_normals=True)

    @cached_property
    def etag(self):
        """Allow the browser to reuse the mesh across object changes."""
        return f'"{sha256(self.glb).hexdigest()}"'

    def transforms(self, opening):
        """Return TCP-relative link transforms for a fixed inner gap in meters."""
        q = position_for_gap(self.tool, opening)
        poses = {"world": np.eye(4)}
        for name, parent, local, drive in self.frames:
            pose = poses[parent] @ local
            if drive:
                angle = np.polynomial.polynomial.polyval(q, drive["polycoef"])
                rotation = Rotation.from_rotvec(np.array(drive["axis"]) * angle)
                pose[:3, :3] = pose[:3, :3] @ rotation.as_matrix()
            poses[name] = pose
        return poses

    @lru_cache(maxsize=32)
    def sweeps(self, opening, approach):
        """Sweep each oriented collision box along the straight TCP approach.

        A box translated without rotation sweeps exactly the convex hull of
        its two endpoint boxes. Keep links separate to preserve the jaw gap.
        """
        poses = self.transforms(opening)
        result = []
        for parent, local, size in self.boxes:
            box = trimesh.creation.box(extents=size, transform=poses[parent] @ local)
            corners = np.asarray(box.vertices)
            endpoints = np.vstack((corners, corners - [0, 0, approach]))
            result.append(trimesh.convex.convex_hull(endpoints))
        return result
