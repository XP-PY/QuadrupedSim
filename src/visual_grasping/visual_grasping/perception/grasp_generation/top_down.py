"""Generate depth-only overhead grasp candidates from the target geometry."""

import numpy as np

from visual_grasping.interfaces import GraspCandidate, Observation, TargetSelected
from visual_grasping.perception.geometry import estimate_target_bounds


class TopDown:
    """Provide a depth-only geometry comparison using the same candidate contract."""

    def __init__(self, support_z_m: float = 0.0):
        """Set the support surface height in the planning frame, in meters."""
        self.support_z_m = support_z_m

    def generate(self, target: TargetSelected, observation: Observation) -> list[GraspCandidate]:
        """Propose two orientations aligned with the visible principal axes."""
        points = observation.scene_points_m[target.mask_for_points(observation)]
        center_m, size_m = estimate_target_bounds(points, self.support_z_m)
        centered = points[:, :2] - center_m[:2]
        _, axes = np.linalg.eigh(centered.T @ centered)
        candidates = []
        for axis in axes.T:
            direction = np.array([*axis, 0.0])
            downward = np.array([0.0, 0.0, -1.0])
            pose = np.eye(4)
            pose[:3, :3] = np.column_stack((direction, np.cross(downward, direction), downward))
            pose[:3, 3] = center_m
            pose[2, 3] = max(pose[2, 3], center_m[2] - size_m[2] / 2 + 0.033)
            candidates.append(GraspCandidate(
                pose, observation.planning_frame, observation.stamp_ns, 1.0, source="top_down"
            ))
        return candidates
