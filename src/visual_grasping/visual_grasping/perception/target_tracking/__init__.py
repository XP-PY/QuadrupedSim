"""Single-object RGB-D pose tracking with optional upstream GPU runtimes."""

from dataclasses import dataclass
from typing import Protocol

import numpy as np

from visual_grasping.interfaces import Observation, TargetSelected


@dataclass(frozen=True)
class TargetPose:
    """One measurement of a rigid reference attached to the selected instance.

    Attributes:
        stamp_ns: Depth capture time in nanoseconds.
        frame: Planning frame of the output transform.
        reference: 'mesh' for the CAD origin or 'seed_camera' for an object-fixed
            frame coincident with the first optical frame at initialization.
        planning_from_reference: 4 x 4 reference-to-planning transform in meters.
    """

    stamp_ns: int
    frame: str
    reference: str
    planning_from_reference: np.ndarray

    def motion_from(self, seed: "TargetPose") -> np.ndarray:
        """Return the rigid motion carrying a planning-frame grasp from the same track."""
        if (self.frame, self.reference) != (seed.frame, seed.reference):
            raise ValueError("The seed and current pose must use the same frames.")
        return self.planning_from_reference @ np.linalg.inv(seed.planning_from_reference)


@dataclass(frozen=True)
class TrackingStatus:
    """Diagnostics for the last observation, including withheld poses.

    Attributes:
        state: initialized, tracking, suspect, lost, or recovered. A suspect
            or lost frame has no usable pose.
        mask_iou: Overlap of the tracked CAD silhouette and the current video
            mask, or None when the prior pose was not refined.
        mask_pixels: Number of foreground pixels in the video mask, if available.
        registration_attempted: Whether recovery invoked global CAD registration.
        registration_iou: Overlap after recovery registration, if a pose was found.
        mask_check: Diagnostic match, suspect or lost verdict in log-only mode.
        valid_mask_pixels: Mask pixels with valid depth in log-only mode.
    """

    state: str
    mask_iou: float | None = None
    mask_pixels: int | None = None
    registration_attempted: bool = False
    registration_iou: float | None = None
    mask_check: str | None = None
    valid_mask_pixels: int | None = None


class TargetTracker(Protocol):
    """Process one selected instance in chronological order."""

    last_status: TrackingStatus | None

    def initialize(self, observation: Observation, target: TargetSelected) -> TargetPose:
        """Register a new reference or raise if the first frame cannot initialize it."""
        ...

    def update(self, observation: Observation) -> TargetPose | None:
        """Return a pose or None. Continue feeding frames after loss for recovery."""
        ...


def seed_mask(observation, target):
    """Resolve either selection mask into an image aligned with valid depth."""
    mask = np.zeros(observation.depth_m.shape, dtype=bool)
    mask[observation.valid_depth_mask] = target.mask_for_points(observation)
    return mask


def depth_image(observation):
    """Map invalid depth samples to the zero value expected by both backends."""
    return np.where(observation.valid_depth_mask, observation.depth_m, 0).astype(np.float32)


class PoseStream:
    """Check frame order and convert camera-relative results at capture time."""

    def __init__(self, reference):
        """Create an uninitialized single-target stream."""
        self.reference = reference
        self.stamp_ns = None
        self.last_status = None

    def begin(self, obs):
        """Reset stream metadata for a new seed image."""
        self.last_status = TrackingStatus("initialized")
        self.frames = (obs.planning_frame, obs.frame)
        self.stamp_ns = obs.stamp_ns

    def advance(self, obs):
        """Require matching coordinate frames and a strictly newer timestamp."""
        if self.stamp_ns is None or (obs.planning_frame, obs.frame) != self.frames:
            raise ValueError("Initialize this tracker in the current frames first.")
        if obs.stamp_ns <= self.stamp_ns:
            raise ValueError("Tracking frames must have increasing timestamps.")
        self.stamp_ns = obs.stamp_ns

    def pose(self, obs, camera_from_reference):
        """Reject malformed transforms before applying the capture-time camera TF."""
        pose = np.asarray(camera_from_reference, dtype=float)
        if (pose.shape != (4, 4) or not np.isfinite(pose).all()
                or not np.allclose(pose[3], [0, 0, 0, 1], atol=1e-5)
                or not np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=0.01)
                or np.linalg.det(pose[:3, :3]) < 0):
            raise ValueError("The tracker returned an invalid rigid transformation.")
        return TargetPose(obs.stamp_ns, obs.planning_frame, self.reference,
                          obs.planning_from_camera @ pose)
