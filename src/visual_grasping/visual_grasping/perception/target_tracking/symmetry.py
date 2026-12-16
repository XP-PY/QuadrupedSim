"""Choose equivalent CAD orientations for explicitly symmetric preset objects."""

from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

from visual_grasping.perception.target_tracking import TargetPose


def equivalent_pose(pose: TargetPose, symmetry: str | None, seed: TargetPose | None = None) -> TargetPose:
    """Choose the equivalent orientation closest to the planning axes or a locked seed.

    Args:
        pose: Unmodified FoundationPose estimate in the planning frame.
        symmetry: 'cube' for the 24 proper rotations of a centered uniform cube,
            'axial' for continuous rotation around the mesh Z axis, or None.
            The mesh origin must lie on the declared symmetry axes.
        seed: Initial pose used to place reviewed TCPs. Omit on registration.

    Returns:
        A pose with the same origin and timestamp. The tracker retains its raw pose.

    Raises:
        ValueError: The symmetry or reference frame is unsupported.
    """
    if symmetry is None:
        return pose
    if pose.reference != "mesh" or (seed is not None and
                                    (seed.reference != "mesh" or seed.frame != pose.frame)):
        raise ValueError("Symmetry correction requires mesh poses in one planning frame.")
    anchor = np.eye(3) if seed is None else seed.planning_from_reference[:3, :3]
    transform = pose.planning_from_reference.copy()
    relative = anchor.T @ transform[:3, :3]
    if not np.isfinite(relative).all():
        raise ValueError("Cannot resolve a non-finite mesh orientation.")
    if symmetry == "cube":
        rotation = Rotation.from_matrix(relative).reduce(right=Rotation.create_group("O"))
    elif symmetry == "axial":
        # Shortest rotation from local +Z to the measured axis. Never flip the
        # bottle upside down to minimize the angle; tilt must still be checked.
        x, y, z = relative[:, 2]
        if z <= -1 + 1e-10:
            return pose
        rotation = Rotation.from_quat([-y, x, 0.0, 1.0 + z])
    else:
        raise ValueError(f"Unsupported preset symmetry: {symmetry}.")
    transform[:3, :3] = anchor @ rotation.as_matrix()
    return replace(pose, planning_from_reference=transform)
