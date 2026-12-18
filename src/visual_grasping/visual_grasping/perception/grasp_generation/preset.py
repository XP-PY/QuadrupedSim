"""Validate reviewed object-frame grasps and transform them into the planning frame."""

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from visual_grasping.interfaces import GraspCandidate
from visual_grasping.tool_geometry import gripper_id


def tcp_pose(row, tool):
    """Decode a reviewed metric TCP and verify its jaw and approach limits."""
    xyz = np.asarray(row["position_m"], dtype=float)
    quat = np.asarray(row["quaternion_xyzw"], dtype=float)
    if (xyz.shape != (3,) or quat.shape != (4,) or not np.isfinite(xyz).all()
            or not np.isclose(np.linalg.norm(quat), 1.0, atol=1e-5)):
        raise ValueError("Expected a finite XYZ position and a unit XYZW quaternion.")
    if not tool["min_gap_m"] - 1e-8 <= row["opening_m"] <= tool["max_gap_m"] + 1e-8:
        raise ValueError("The reviewed jaw opening is outside the gripper limits.")
    if not 0.005 <= row["approach_m"] <= 0.3:
        raise ValueError("The reviewed approach must be between 5 and 300 mm.")
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_quat(quat).as_matrix()
    pose[:3, 3] = xyz
    return pose


def validate_library(data, object_id, tool):
    """Check schema and identity before using a saved selection in either application."""
    if (not isinstance(data, dict) or data.get("version") != 1
            or data.get("object_id") != object_id or data.get("frame") != "object"
            or data.get("gripper") != gripper_id(tool)):
        raise ValueError("Preset version, object frame, mesh key or gripper does not match.")
    rows = data.get("grasps")
    if not isinstance(rows, list) or not 1 <= len(rows) <= 500:
        raise ValueError("A library needs 1 to 500 reviewed grasps.")
    try:
        for index, row in enumerate(rows, 1):
            if row["priority"] != index or not np.isfinite(row["score"]):
                raise ValueError("Expected consecutive priorities and finite scores.")
            tcp_pose(row, tool)
    except (KeyError, TypeError) as error:
        raise ValueError("Invalid grasp library fields.") from error
    return rows


class Preset:
    """Load an offline-tested or manually reviewed library for one registered CAD model."""

    def __init__(self, config, tool):
        """Bind the instance to the same original mesh frame used by FoundationPose."""
        self.tool = tool
        self.seed = config["preset_seed"]
        if self.seed.reference != "mesh":
            raise ValueError("Presets require a registered mesh reference.")
        path = config["preset_path"]
        try:
            data = yaml.safe_load(path.read_text(encoding="utf-8"))
        except yaml.YAMLError as error:
            raise ValueError(f"Invalid preset YAML: {path}") from error
        self.rows = validate_library(data, config["preset_object"], tool)

    def generate(self, target, observation):
        """Transform only the selected library entries, retaining the reviewed order."""
        if (self.seed.frame != observation.planning_frame or self.seed.stamp_ns != observation.stamp_ns):
            raise ValueError("The CAD registration and RGB-D observation must match.")
        return [GraspCandidate(
            self.seed.planning_from_reference @ tcp_pose(row, self.tool),
            self.seed.frame, self.seed.stamp_ns, float(row["score"]), float(row["opening_m"]),
            source="preset", approach_m=float(row["approach_m"]),
        ) for row in self.rows]
