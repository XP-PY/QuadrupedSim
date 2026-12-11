"""Shared interface and implementations for selecting a grasp target."""

from typing import Protocol

from visual_grasping.interfaces import Observation, TargetQuery, TargetSelected

from .depth_cluster import DepthCluster
from .sam3 import Sam3Selector

__all__ = ["DepthCluster", "Sam3Selector", "TargetSelector"]


class TargetSelector(Protocol):
    """Select a single grasp target from an RGB-D observation."""

    def select(self, observation: Observation, query: TargetQuery = TargetQuery()) -> TargetSelected:
        """Identify the requested object in the observation.

        Args:
            observation: A synchronized RGB-D frame with its capture-time transform.
            query: Optional cues identifying which object to select.

        Returns:
            Image or point labels identifying one object in this observation.

        Raises:
            RuntimeError: No suitable single target can be selected.
            ValueError: The observation or query is invalid for this selector.
        """
        ...
