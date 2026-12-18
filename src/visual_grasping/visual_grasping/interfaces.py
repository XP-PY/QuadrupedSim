"""Data passed between visual grasping components."""

from dataclasses import dataclass
from functools import cached_property

import numpy as np


@dataclass(frozen=True)
class Observation:
    """A synchronized RGB-D frame in the camera optical convention.

    Attributes:
        rgb: H x W x 3 RGB8 image aligned with depth.
        depth_m: H x W axial depth image in meters.
        intrinsics: 3 x 3 pinhole calibration matrix.
        stamp_ns: Image capture time in nanoseconds.
        frame: Optical frame with right, down, and forward axes.
        planning_frame: Frame in which the work surface is defined.
        planning_from_camera: 4 x 4 transform at the image capture time.
    """

    rgb: np.ndarray
    depth_m: np.ndarray
    intrinsics: np.ndarray
    stamp_ns: int
    frame: str
    planning_frame: str
    planning_from_camera: np.ndarray

    @cached_property
    def valid_depth_mask(self) -> np.ndarray:
        """Return the H x W mask of finite, positive depth samples."""
        return np.isfinite(self.depth_m) & (self.depth_m > 0)

    @cached_property
    def camera_points_m(self) -> np.ndarray:
        """Project valid pixels in row-major order into the optical frame.

        Returns:
            N x 3 XYZ points in meters, in the order of the valid depth pixels.

        Raises:
            ValueError: The camera intrinsics have non-positive focal lengths.
        """
        rows, cols = np.nonzero(self.valid_depth_mask)
        z = self.depth_m[rows, cols]
        fx, fy = self.intrinsics[0, 0], self.intrinsics[1, 1]
        if min(fx, fy) <= 0:
            raise ValueError("The RGB-D camera calibration has no positive focal lengths.")
        return np.column_stack(((cols - self.intrinsics[0, 2]) * z / fx,
                                (rows - self.intrinsics[1, 2]) * z / fy, z))

    @cached_property
    def scene_points_m(self) -> np.ndarray:
        """Transform camera points to planning-frame meters without reordering the mask."""
        xyz = self.camera_points_m
        transform = self.planning_from_camera
        return (xyz @ transform[:3, :3].T + transform[:3, 3]).astype(np.float32)


@dataclass(frozen=True)
class TargetQuery:
    """Describe the object the task should select.

    Attributes:
        text: Natural-language description of the target, if supplied.
        pixel_uv: Target point as an original image (column, row) pair, if supplied.
        box_xyxy: Target box as (left, top, right, bottom) pixel edges in the source image.
        fallback_text: Optional alternative phrase for the same instance on a text miss.
    """

    text: str | None = None
    pixel_uv: tuple[int, int] | None = None
    box_xyxy: tuple[int, int, int, int] | None = None
    fallback_text: str | None = None


@dataclass(frozen=True)
class TargetSelected:
    """Identify one selected object in the source observation.

    At least one mask is required. When both are provided, their labels must
    agree at the valid depth pixels.

    Attributes:
        image_mask: H x W boolean mask aligned with the source RGB-D image.
        point_mask: N-element boolean mask aligned with the source observation's
            scene points in valid-depth pixel order.
    """

    image_mask: np.ndarray | None = None
    point_mask: np.ndarray | None = None

    def __post_init__(self) -> None:
        """Require at least one boolean mask of the expected dimensionality."""
        if self.image_mask is None and self.point_mask is None:
            raise ValueError("A selected target requires an image mask or a point mask.")
        if self.image_mask is not None and (
            self.image_mask.ndim != 2 or self.image_mask.dtype != np.bool_
        ):
            raise ValueError("The target image mask must be a two-dimensional boolean array.")
        if self.point_mask is not None and (
            self.point_mask.ndim != 1 or self.point_mask.dtype != np.bool_
        ):
            raise ValueError("The target point mask must be a one-dimensional boolean array.")

    def mask_for_points(self, observation: Observation) -> np.ndarray:
        """Resolve the selected object against its source observation's points.

        Args:
            observation: The RGB-D observation used to produce the selection.

        Returns:
            An N-element boolean mask aligned with the observed scene points.

        Raises:
            ValueError: The masks are inconsistent with the observation or each other.
            RuntimeError: The target has no valid depth points.
        """
        mask = self.point_mask
        if self.image_mask is not None:
            if self.image_mask.shape != observation.depth_m.shape:
                raise ValueError("The target image mask and depth image must have the same shape.")
            projected = self.image_mask[observation.valid_depth_mask]
            if mask is not None and not np.array_equal(mask, projected):
                raise ValueError("The target image and point masks label different depth points.")
            mask = projected
        if mask is None or mask.shape != (np.count_nonzero(observation.valid_depth_mask),):
            raise ValueError("The target point mask must match the number of valid depth points.")
        if not np.any(mask):
            raise RuntimeError("The selected target contains no valid depth points.")
        return mask


@dataclass(frozen=True)
class GraspCandidate:
    """A candidate expressed at the project's two-finger TCP.

    Attributes:
        pose: 4 x 4 homogeneous transform with translation in meters, +Z
            pointing into the grasp and +X along the closing direction.
        frame: Reference frame of pose.
        stamp_ns: Source observation timestamp in nanoseconds.
        score: Generator-specific score used for ordering within a run.
        opening_m: Suggested inner jaw gap in meters, if available.
        source: Generator or generator branch which produced the candidate.
        approach_m: Optional reviewed insertion distance in meters along TCP +Z.
    """

    pose: np.ndarray
    frame: str
    stamp_ns: int
    score: float
    opening_m: float | None = None
    source: str = ""
    approach_m: float | None = None
