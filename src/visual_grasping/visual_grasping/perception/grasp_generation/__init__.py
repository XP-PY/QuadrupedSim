"""Shared interface and implementations for proposing grasp poses."""

from typing import Protocol

from visual_grasping.interfaces import GraspCandidate, Observation, TargetSelected

from .anygrasp import AnyGrasp
from .graspgenx import GraspGenX
from .preset import Preset

__all__ = ["GRASP_GENERATORS", "GraspGenerator", "AnyGrasp", "GraspGenX", "Preset"]


GRASP_GENERATORS = {"graspgenx": GraspGenX, "anygrasp": AnyGrasp, "preset": Preset}


class GraspGenerator(Protocol):
    """Generate candidate grasps using the project's TCP convention."""

    def generate(self, target: TargetSelected, observation: Observation) -> list[GraspCandidate]:
        """Propose grasps for the target extracted from the given observation.

        Args:
            target: Image or point labels for the selected object in the observation.
            observation: The source RGB-D observation with its frame and capture time.

        Returns:
            TCP candidates in the observation's planning frame and at its capture
            time. An empty list means no usable candidates were proposed.

        Raises:
            RuntimeError: The inference backend could not produce a response.
        """
        ...
