"""MoveIt target geometry in the same local frame as the registered CAD."""

from dataclasses import dataclass, replace
from pathlib import Path
import xml.etree.ElementTree as ET

from geometry_msgs.msg import Point
from moveit_msgs.msg import CollisionObject
import numpy as np
from shape_msgs.msg import Mesh, MeshTriangle
from std_msgs.msg import Header
import trimesh

from visual_grasping.perception.target_tracking.foundationpose import load_mesh
from .planner import TARGET, ros_pose


def collision_parts(spec, scene):
    """Load prepared convex parts or the registered mesh itself in object coordinates.

    Only object-local shape offsets are read. A scene body's placement must
    never enter the planner, including when replaying a simulated camera.
    """
    path = Path(spec.get("path", ""))
    description = path.parent.parent / "model.xml"
    if path.name == "cad.stl" and description.is_file():
        root = ET.parse(description)
        parts = root.findall("worldbody/body/geom[@group='3']")
        if parts:
            for part in parts:
                asset = root.find(f"asset/mesh[@name='{part.get('mesh')}']")
                if asset is None or {"quat", "euler", "axisangle", "xyaxes", "zaxis"} & set(part.keys()):
                    raise ValueError("Expected an unrotated, prepared collision mesh.")
                mesh = trimesh.load(description.parent / asset.get("file"), force="mesh", process=False)
                mesh.apply_scale(np.fromstring(asset.get("scale", "1 1 1"), sep=" "))
                mesh.apply_translation(np.fromstring(part.get("pos", "0 0 0"), sep=" "))
                mesh.apply_scale(float(spec.get("scale_to_m", 1.)))
                yield mesh
            return
    yield load_mesh(spec, scene)


def mesh_message(mesh):
    """Convert indexed triangles in meters to the MoveIt wire format."""
    if mesh.is_empty or not np.isfinite(mesh.vertices).all():
        raise ValueError("Invalid collision mesh vertices.")
    return Mesh(
        vertices=[Point(x=x, y=y, z=z) for x, y, z in mesh.vertices.tolist()],
        triangles=[MeshTriangle(vertex_indices=ids) for ids in mesh.faces.tolist()],
    )


@dataclass(frozen=True)
class TargetMesh:
    """Share immutable mesh messages across planning and tracked pose updates.

    Attributes:
        meshes: Collision surfaces expressed in the registered CAD frame.
        vertices: Stacked local XYZ vertices in meters for support checks.
        transform: Estimated planning-from-object transform, shape (4, 4).
        support_z: Height of the resting support in the planning frame in meters.
    """

    meshes: list[Mesh]
    vertices: np.ndarray
    transform: np.ndarray
    support_z: float

    @classmethod
    def load(cls, spec, scene, transform, support_z):
        """Build geometry once for a registered instance."""
        parts = list(collision_parts(spec, scene))
        return cls([mesh_message(m) for m in parts], np.vstack([m.vertices for m in parts]),
                   transform.copy(), float(support_z))

    def moved(self, delta):
        """Apply tracking relative to the original estimate without accumulating corrections."""
        return replace(self, transform=delta @ self.transform)

    def supported_pose(self, translation_xy=None):
        """Keep a resting mesh above the known support despite depth noise.

        During pickup preserve positive clearance. After release the object
        settles onto the support at the planned horizontal displacement.
        This correction affects collision geometry only, never the grasp TCP.
        """
        pose = self.transform.copy()
        minimum = self.support_z + .00025 - (self.vertices @ pose[2, :3]).min()
        if translation_xy is None:
            pose[2, 3] = max(pose[2, 3], minimum)
        else:
            pose[:2, 3] += translation_xy
            pose[2, 3] = minimum
        return pose

    def world_object(self, frame, translation_xy=None):
        """Place the target in the planning world at pickup or after release."""
        return CollisionObject(
            id=TARGET, header=Header(frame_id=frame), operation=CollisionObject.ADD,
            pose=ros_pose(self.supported_pose(translation_xy)), meshes=self.meshes,
            mesh_poses=[ros_pose(np.eye(4)) for _ in self.meshes],
        )
