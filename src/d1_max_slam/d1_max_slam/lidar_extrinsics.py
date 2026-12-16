"""Read D1 Max point-cloud mounting transforms without requiring ROS."""

from pathlib import Path

import numpy as np
import yaml


LIDAR_FRAMES = {"front": "rslidar_head", "rear": "rslidar_tail"}


def load_extrinsics(path, base_frame="base_link"):
    """Load rigid sensor-to-body matrices, rejecting wrong parents and reflections."""
    document = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(document, dict) or document.get("base_frame") != base_frame:
        raise ValueError(f"Expected extrinsics relative to {base_frame!r} in {path}.")
    transforms = document.get("transforms")
    if not isinstance(transforms, dict) or set(transforms) != set(LIDAR_FRAMES.values()):
        raise ValueError(f"Expected transforms for both D1 Max AIRY frames in {path}.")
    matrices = {}
    for frame, rows in transforms.items():
        matrix = np.asarray(rows, dtype=float)
        if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
                or not np.array_equal(matrix[3], [0, 0, 0, 1])
                or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), rtol=0, atol=1e-6)
                or np.linalg.det(matrix[:3, :3]) < 0 or frame == base_frame):
            raise ValueError(f"Invalid rigid transform for {frame} in {path}.")
        matrices[frame] = matrix
    return matrices


def ros_transform(matrix):
    """Build a ROS Transform only in the node or replay process with ROS and SciPy."""
    from geometry_msgs.msg import Transform
    from scipy.spatial.transform import Rotation

    transform = Transform()
    p, q = transform.translation, transform.rotation
    p.x, p.y, p.z = matrix[:3, 3].tolist()
    q.x, q.y, q.z, q.w = Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()
    return transform
