"""Tessellate a specific CTAG2F120D assembly in the Nova 5 flange frame."""

from hashlib import sha256

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SHELL
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Iterator


STEP_SHA256 = "9c2e8cda53a9f3aa1ae51df44bee3a5642622cbd63d5b861742c1deff8dae4ac"
# Center of the 418-01 mating face. STEP +Y is the approach direction.
ORIGIN_MM = np.array([1060.9837, -97.13367, 38.35795])
FLANGE_FROM_STEP = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])

# Fixed registration of the original STEP, independent of the simulated mount.
# Undo it once so a new installation moves the entire camera with its optics.
CAD_LENS_MM = np.array([0.0, 110.53, 21.46])
CAD_TILT_RAD = np.deg2rad(20)

# The vendor exported the mechanism as unnamed shells, not separate links.
# The two lists in each row are the +X and -X halves of the assembly.
LINK_SHELLS = {
    "carrier": ([75, 136], [5, 121]),
    "follower": ([88, 131, 24, 29, 82, 85, 102], [117, 105, 6, 19, 27, 39, 95]),
    "crank": ([18, 35, 37, 120, 130, 137], [84, 114, 3, 10, 22, 48]),
    "rocker": ([49, 100], [23, 134]),
    "drive": ([64, 65], [77, 2]),
    "holder": ([34, 36, 62, 63, 66, 70, 71, 91, 104, 138],
               [47, 14, 32, 69, 79, 90, 93, 94, 125, 135]),
}
# The straight, unrestrained cable is not rigidly mounted to the flange.
CABLE = {8, 33, 38, 50, 52, 53, 54, 55, 56, 57, 58, 59, 92}


def tessellate(shell):
    """Return face triangles in millimeters, applying each assembly location once."""
    faces = TopExp_Explorer(shell, TopAbs_FACE)
    result = []
    while faces.More():
        face = TopoDS.Face_s(faces.Current())
        faces.Next()
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        if mesh is None or not mesh.NbTriangles():
            continue
        transform = location.Transformation()
        points = np.array([mesh.Node(i).Transformed(transform).Coord()
                           for i in range(1, mesh.NbNodes() + 1)])
        indices = np.array([mesh.Triangle(i).Get() for i in range(1, mesh.NbTriangles() + 1)])
        if face.Orientation() == TopAbs_REVERSED:
            indices = indices[:, ::-1]
        result.append(points[indices - 1])
    if not result:
        return np.empty((0, 3, 3))
    return (np.concatenate(result) - ORIGIN_MM) @ FLANGE_FROM_STEP.T


def camera_local(triangles):
    """Convert flange-frame CAD vertices in mm to the sensor's optical frame."""
    c, s = np.cos(CAD_TILT_RAD), np.sin(CAD_TILT_RAD)
    flange_from_sensor = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    return (triangles - CAD_LENS_MM) @ flange_from_sensor


def read_assembly(path):
    """Split the six STEP occurrences into rigid groups at the supplied closed pose.

    Raises:
        ValueError: A different STEP revision or kernel produced an unknown topology.
    """
    if sha256(path.read_bytes()).hexdigest() != STEP_SHA256:
        raise ValueError("Unrecognized STEP revision. Verify the shell map before converting it.")
    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone or not reader.TransferRoots():
        raise ValueError("Open CASCADE could not read the assembly.")
    parts = []
    it = TopoDS_Iterator(reader.OneShape())
    while it.More():
        part = it.Value()
        it.Next()
        BRepMesh_IncrementalMesh(part, 0.08, False, 0.30, True)
        shells = TopExp_Explorer(part, TopAbs_SHELL)
        surfaces = []
        while shells.More():
            surfaces.append(tessellate(shells.Current()))
            shells.Next()
        parts.append(surfaces)
    if len(parts) != 6 or [len(group) for group in parts[:5]] != [139, 2, 2, 1, 1]:
        raise ValueError("Unexpected shell order. Use the pinned Open CASCADE version.")
    body, left, right, flange, bracket, camera = parts
    groups = {"flange": flange[0], "bracket": bracket[0], "camera": camera_local(np.concatenate(camera))}
    assigned = set(CABLE)
    for index, (side, finger) in enumerate((("left", left), ("right", right))):
        groups[side + "_back"] = finger[0]
        groups[side + "_pad"] = finger[1]
        for name, halves in LINK_SHELLS.items():
            ids = halves[index]
            groups[side + "_" + name] = np.concatenate([body[i] for i in ids])
            assigned.update(ids)
    groups["housing"] = np.concatenate([b for i, b in enumerate(body) if i not in assigned])
    for side, sign in (("left", 1), ("right", -1)):
        pad = groups[side + "_pad"].reshape(-1, 3)
        if (not np.allclose(np.ptp(pad, axis=0), [2.5, 40, 65], atol=0.02)
                or abs(np.min(sign * pad[:, 0]) + 0.4365) > 0.02):
            raise ValueError("Unexpected fingertip geometry or orientation.")
    return groups
