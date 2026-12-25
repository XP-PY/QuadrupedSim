"""Register with FoundationPose and track the uncentered CAD with DLR M3T."""

from hashlib import sha256
import os
from pathlib import Path

import numpy as np

from . import depth_image
from .foundationpose import FoundationPoseTracker


class M3TStream:
    """Track a supplied world-frame seed without loading a registration or mask model."""

    def __init__(self, config, mesh):
        """Cache M3T's region and depth models by metric mesh and view sampling."""
        import wrist_m3t

        self.divides = int(config["view_divides"])
        obj = mesh.export(file_type="obj", include_texture=False, include_normals=False)
        key = sha256(obj.encode()).hexdigest()
        self.folder = Path(os.environ["TRACKING_RUNTIME_DIR"]) / "m3t-models" / f"{key}-{self.divides}"
        self.folder.mkdir(parents=True, exist_ok=True)
        (self.folder / "mesh.obj").write_text(obj, encoding="utf-8")
        self.native = None
        self.tracker_type = wrist_m3t.Tracker

    def step(self, obs, seed=None):
        """Initialize with a world-frame CAD pose or advance the existing RGB-D stream.

        The input uses optical depth in meters. The native camera expects millimeters.
        Subsequent frames must use the same intrinsics and resolution.
        """
        if self.native is None:
            height, width = obs.depth_m.shape
            self.native = self.tracker_type(str(self.folder), obs.intrinsics, width, height, self.divides)
        depth = np.clip(np.rint(depth_image(obs) * 1000), 0, 65535).astype(np.uint16)
        return self.native.step(obs.rgb, depth, obs.planning_from_camera, seed)


class M3TTracker(FoundationPoseTracker):
    """Reuse the mask verifier and global registration, replacing only refinement."""

    def __init__(self, config, mesh, scratch, sam2_checkpoint):
        """Initialize FoundationPose for registration and M3T for subsequent frames."""
        super().__init__(config, mesh, scratch, sam2_checkpoint)
        self.stream = M3TStream(config, mesh)

    def _register(self, obs, mask):
        """Reset M3T at each global registration, including verified recovery attempts."""
        pose = super()._register(obs, mask)
        if pose is not None:
            self.stream.step(obs, obs.planning_from_camera @ pose)
        return pose

    def _refine(self, obs):
        """Convert M3T's world pose to the optical frame used by the verifier."""
        pose = np.linalg.inv(obs.planning_from_camera) @ self.stream.step(obs)
        if self.verifier is not None:
            import torch

            centered = self.estimator.get_tf_to_centered_mesh()
            self.estimator.pose_last = torch.as_tensor(pose, device=centered.device,
                                                       dtype=centered.dtype) @ torch.linalg.inv(centered)
        return pose
