"""Read paired AIRY clouds and apply transforms from a sensor into a common frame."""

import json
from pathlib import Path

import numpy as np

from d1_max_slam.lidar_extrinsics import load_extrinsics


# Keep the nominal comparison and the robot launch on the same URDF convention.
_CONFIG = Path(__file__).resolve().parents[3] / "src/d1_max_slam/config/calibration/d1_max_lidar.yaml"
_MOUNTS = load_extrinsics(_CONFIG)
BASE_FRONT = _MOUNTS["rslidar_head"]
BASE_REAR = _MOUNTS["rslidar_tail"]
NOMINAL = np.linalg.inv(BASE_FRONT) @ BASE_REAR


def transform(pose, points):
    """Apply an SE(3) transform to rows of Cartesian points in meters."""
    return points @ pose[:3, :3].T + pose[:3, 3]


def read_poses(scans, path):
    """Check that the independent trajectories use exactly these paired timestamps."""
    with np.load(scans / "index.npz") as index, np.load(path) as poses:
        stamps = index["stamps"]
        if not np.array_equal(stamps, poses["stamps"]) or poses["start_ns"] != index["start_ns"]:
            raise ValueError("Scan pairs and trajectories must have identical timestamps.")
        time = (stamps[:, 0] - index["start_ns"]) * 1e-9
        return time, poses["front"], poses["rear"]


def read_candidate(path):
    """Load a rigid rear-to-front candidate with an explicit frame convention."""
    result = json.loads(path.read_text(encoding="utf-8"))
    if result["source"] != "rslidar_tail" or result["target"] != "rslidar_head":
        raise ValueError("Expected the transform from rslidar_tail to rslidar_head.")
    matrix = np.asarray(result["T_front_rear"], dtype=float)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[3], [0, 0, 0, 1])
            or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-6)
            or np.linalg.det(matrix[:3, :3]) < 0):
        raise ValueError("Invalid rigid transform.")
    return matrix, result
