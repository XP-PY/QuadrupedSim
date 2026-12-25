"""Adapt Point2Pose's official model-based pipeline to metric CAD grasps."""

from pathlib import Path

import cv2
import numpy as np

from . import PoseStream, TrackingStatus, depth_image, seed_mask


def viewport(mask, intrinsics, crop_size, resolution):
    """Lock the upstream square viewport at the selected instance on the first frame.

    Returns:
        Image row and column slices and the intrinsics after cropping and resizing.
    """
    h, w = mask.shape
    y, x = np.nonzero(mask)
    if not len(x):
        raise ValueError("Point2Pose requires a nonempty selection.")
    size = min(h, w, max(crop_size, int(np.ptp(x)) + 1, int(np.ptp(y)) + 1))
    x0 = int(np.clip((int(x.min()) + int(x.max()) + 1 - size) // 2, 0, w - size))
    y0 = int(np.clip((int(y.min()) + int(y.max()) + 1 - size) // 2, 0, h - size))
    k = np.array(intrinsics, dtype=float, copy=True)
    k[:2, 2] -= [x0, y0]
    k[:2] *= resolution / size
    return (slice(y0, y0 + size), slice(x0, x0 + size)), k


class Point2PoseModelTracker(PoseStream):
    """Use the upstream fixed map for both registration and subsequent frames."""

    def __init__(self, settings, source, weights, sam2_checkpoint, scratch, mesh):
        """Prepare an isolated map and keep the original mesh for surface queries."""
        from omegaconf import OmegaConf
        import torch

        super().__init__("mesh")
        self.registration_mesh = mesh
        self.pipeline = None
        self.index = 0
        self.config = cfg = OmegaConf.load(source / settings["config"])
        self.crop_size = int(settings.get("crop_size_px", cfg.input.params.crop_size))
        if self.crop_size < 0:
            raise ValueError("Point2Pose crop size cannot be negative.")
        self.resolution = int(cfg.input.params.track_res)
        cfg.pipeline.params.debug_level = 0
        cfg.pipeline.params.debug_dir = str(scratch)
        cfg.sampler.params.debug_level = 0
        cfg.sampler.params.debug_dir = str(Path(scratch) / "sampler")
        cfg.tracker.params.checkpoint_path = str(weights / "causal_bootstapir_checkpoint.pt")
        cfg.segmenter.params.model_cfg = "configs/sam2.1/sam2.1_hiera_s.yaml"
        cfg.segmenter.params.checkpoint = str(sam2_checkpoint)
        torch.hub.set_dir(str(weights / "hub"))
        model = cfg.model_tracking.params
        model.debug_save_views = False
        model.render_dir = str(Path(scratch) / "renders")
        model.envmap_path = str(source / model.envmap_path)
        model.map_path = str(Path(scratch) / "map.pkl")
        model.mesh_path = str(Path(scratch) / "object.obj")
        mesh.export(model.mesh_path)
        # Match the renderer after OBJ loading, including duplicated UV seams.
        from point2pose.model_tracking.nvdiffrast_renderer import NvdiffrastRenderer

        vertices, *_ = NvdiffrastRenderer._load_mesh(model.mesh_path, model.mesh_scale)
        self.centered_from_mesh = np.eye(4)
        self.centered_from_mesh[:3, 3] = -vertices.mean(axis=0)

    def _image(self, image, interpolation):
        """Apply the fixed sensor viewport to RGB, depth or the seed mask."""
        if not self.crop_size:
            return image.copy()
        return cv2.resize(image[self.crop], (self.resolution, self.resolution), interpolation=interpolation)

    def _step(self, obs):
        """Suppress upstream held poses, including the identity before first lock."""
        from point2pose.data_types.frame import Frame

        frame = Frame(id=self.index, rgb=self._image(obs.rgb, cv2.INTER_LINEAR),
                      depth=self._image(depth_image(obs), cv2.INTER_NEAREST),
                      intrinsics=self.intrinsics, depth_factor=1.0, timestamp=obs.stamp_ns / 1e9)
        self.index += 1
        self.pipeline.step(frame)
        obj = self.pipeline.objects[0]
        if obj.lost or obj.pose is None:
            return None
        return self.pose(obs, obj.pose @ self.centered_from_mesh)

    def initialize(self, observation, target):
        """Render the model map and initialize SAM 2 with the selected mask."""
        from point2pose.pipeline.model_tracking_pipeline import ModelTrackingPipeline

        mask = seed_mask(observation, target)
        self.intrinsics = observation.intrinsics
        if self.crop_size:
            self.crop, self.intrinsics = viewport(mask, self.intrinsics, self.crop_size, self.resolution)
        mask = self._image(mask.astype(np.uint8), cv2.INTER_NEAREST).astype(bool)
        shape = mask.shape
        params = self.config.tracker.params
        params.img_height, params.img_width = shape
        self.pipeline = ModelTrackingPipeline(self.config)
        self.pipeline.build_map(self.intrinsics, shape)
        frontend = self.pipeline.frontend
        # The public click helper does not accept an existing instance mask.
        frontend.segmenter.initialize(self._image(observation.rgb, cv2.INTER_LINEAR), mask=mask)
        frontend._segmenter_ready = frontend.segmenter.tracking_started
        if not self.pipeline.segmenter_ready:
            raise RuntimeError("Point2Pose could not initialize the selected instance mask.")
        self.index = 0
        pose = self._step(observation)
        if pose is None:
            raise RuntimeError("Point2Pose could not register the CAD on the initial RGB-D frame.")
        self.begin(observation)
        return pose

    def update(self, observation):
        """Return only live estimates accepted by the upstream registration checks."""
        self.advance(observation)
        pose = self._step(observation)
        state = "recovered" if self.last_status.state == "lost" else "tracking"
        self.last_status = TrackingStatus("lost" if pose is None else state)
        return pose
