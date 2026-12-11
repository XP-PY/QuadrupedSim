"""Select a single object using metric depth and a configured support plane."""

import numpy as np
from scipy.ndimage import label

from visual_grasping.interfaces import Observation, TargetQuery, TargetSelected


class DepthCluster:
    """Segment one isolated foreground component by three-dimensional connectivity."""

    def __init__(self, config):
        """Read the workspace bounds, support height, and minimum point count."""
        self.bounds = np.asarray(config["workspace_m"], dtype=float)
        self.voxel = float(config["cluster_voxel_m"])
        self.min_points = int(config["minimum_target_points"])
        self.surface = float(config["support_z_m"])
        self.shape = tuple(np.ceil((self.bounds[1] - self.bounds[0]) / self.voxel).astype(int))

    def select(self, observation: Observation, query: TargetQuery = TargetQuery()) -> TargetSelected:
        """Label the single foreground cluster in the configured workspace.

        Args:
            observation: The frame whose valid depth points are clustered.
            query: The empty query for automatic single-object selection.

        Returns:
            The target selection expressed as a mask over the observed points.

        Raises:
            ValueError: A cue was supplied, or the depth calibration is invalid.
            RuntimeError: The workspace does not contain a suitable single cluster.
        """
        if query.text is not None or query.pixel_uv is not None or query.box_xyxy is not None:
            raise ValueError("DepthCluster requires an empty target query.")
        points = observation.scene_points_m
        index = np.flatnonzero(
            np.all((points >= self.bounds[0]) & (points < self.bounds[1]), axis=1)
            & (points[:, 2] > self.surface + 0.003)
        )
        if not len(index):
            raise RuntimeError("No foreground was observed in the grasp workspace.")
        cells = np.floor((points[index] - self.bounds[0]) / self.voxel).astype(int)
        occupied = np.zeros(self.shape, dtype=bool)
        occupied[tuple(cells.T)] = True
        components, _ = label(occupied, structure=np.ones((3, 3, 3), dtype=bool))
        point_labels = components[tuple(cells.T)]
        counts = np.bincount(point_labels)
        counts[0] = 0
        best = int(counts.argmax())
        if counts[best] < self.min_points:
            raise RuntimeError(f"Only {counts[best]} connected depth points were found.")
        if np.count_nonzero(counts > max(self.min_points, 0.4 * counts[best])) > 1:
            raise RuntimeError("Multiple foreground objects occupy the single-target workspace.")
        point_mask = np.zeros(len(points), dtype=bool)
        point_mask[index[point_labels == best]] = True
        return TargetSelected(point_mask=point_mask)
