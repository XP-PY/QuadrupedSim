"""Refine KISS-ICP predictions on simulated indoor surfaces."""

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def _plane_step(points, tree, noisy=False):
    """Fit a small rigid correction against planar neighborhoods in the previous scan."""
    distances, indices = tree.query(points, k=12 if noisy else 7)
    # Reject occlusions and neighborhoods too sparse for a local plane.
    valid = (distances[:, 0] < 0.25) & (distances[:, -1] < 0.55)
    neighbors = tree.data[indices[valid]]
    centers = neighbors.mean(axis=1)
    offsets = neighbors - centers[:, None, :]
    values, vectors = np.linalg.eigh(offsets.transpose(0, 2, 1) @ offsets)
    normals = vectors[:, :, 0]
    source = points[valid]
    residual = ((centers - source) * normals).sum(axis=1)
    # A line, a corner, or several depth layers cannot constrain a plane normal.
    ratio = 0.04 if noisy else 0.001
    planar = (values[:, 0] < ratio * values[:, 1]) & (np.abs(residual) < 0.20)
    matrix = np.column_stack((normals, np.cross(source, normals)))[planar]
    residual = residual[planar]
    # Millimeter gates would reject most valid hits with 1 cm range noise.
    tolerances = (0.04, 0.02, None) if noisy else (0.008, 0.001, None)
    for tolerance in tolerances:
        if len(residual) < 30:
            return None
        step, _, rank, _ = np.linalg.lstsq(matrix, residual, rcond=0.01)
        if rank < 6 or np.linalg.norm(step[:3]) > 0.20 or np.linalg.norm(step[3:]) > 0.10:
            return None
        if tolerance is not None:
            keep = np.abs(matrix @ step - residual) < tolerance
            matrix, residual = matrix[keep], residual[keep]
    return step


class PlaneRefinement:
    """Wrap KISS registration before the frontend updates its motion model and map."""

    def __init__(self, registration, noisy=False, deskew=False):
        """Retain the upstream solver and start without a scan pair."""
        self._registration = registration
        self.noisy = noisy
        # Keep part of the scan-to-map rotation when noise and imperfect
        # velocity compensation both affect consecutive-scan plane normals.
        self._rotation_weight = 0.8 if noisy and deskew else 1.0
        self._previous = None
        self._current = None
        self._origin = None

    def set_scan(self, cloud, last_pose):
        """Record the unthinned local cloud and the previous pose in the active submap."""
        self._previous, self._current = self._current, cloud
        self._origin = last_pose

    def align_points_to_map(self, **kwargs):
        """Refine a scan-to-map estimate or return it unchanged on a degenerate pair."""
        estimate = self._registration.align_points_to_map(**kwargs)
        if self._previous is None or len(self._previous) < (12 if self.noisy else 7) or not len(self._current):
            return estimate
        relative = np.linalg.inv(self._origin) @ estimate
        # Sample the finer mapping cloud independently of the thinned ICP source.
        limit = 2000 if self.noisy else 1600
        source = self._current[::max(1, len(self._current) // limit)][:limit]
        points = source @ relative[:3, :3].T + relative[:3, 3]
        step = _plane_step(points, cKDTree(self._previous), self.noisy)
        if step is None:
            return estimate
        relative[:3] = Rotation.from_rotvec(self._rotation_weight * step[3:]).as_matrix() @ relative[:3]
        relative[:3, 3] += step[:3]
        return self._origin @ relative
