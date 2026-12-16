"""Adapter for the upstream Point2Pose model-free online RGB-D pipeline."""

from pathlib import Path

from omegaconf import OmegaConf
import torch

from visual_grasping.perception.target_tracking import PoseStream, TrackingStatus, depth_image, seed_mask


class Point2PoseTracker(PoseStream):
    """Track the rigid reference attached to the target at the seed camera pose."""

    def __init__(self, settings, source, weights, sam2_checkpoint, scratch):
        """Configure upstream SAM 2, SuperPoint and TAPIR without any object model."""
        super().__init__("seed_camera")
        cfg = OmegaConf.load(Path(source) / settings["config"])
        cfg.pipeline.params.min_depth = settings["min_depth_m"]
        cfg.pipeline.params.max_depth = settings["max_depth_m"]
        cfg.pipeline.params.max_num_obj = 1
        cfg.pipeline.params.save_pose = False
        cfg.pipeline.params.debug_dir = str(scratch)
        cfg.segmenter.params.checkpoint = str(sam2_checkpoint)
        cfg.tracker.params.checkpoint_path = str(Path(weights) / "causal_bootstapir_checkpoint.pt")
        for section in ("sampler", "criterion"):
            cfg[section].params.debug_dir = str(Path(scratch) / section)
        torch.hub.set_dir(str(Path(weights) / "hub"))
        self.config = cfg
        self.pipeline = None

    def _step(self, obs, mask=None):
        """Pass metric optical depth and RGB to one upstream causal inference step."""
        from point2pose.data_types.frame import Frame

        frame = Frame(id=self.index, rgb=obs.rgb, depth=depth_image(obs),
                      intrinsics=obs.intrinsics, depth_factor=1.0,
                      timestamp=obs.stamp_ns / 1e9, mask=mask)
        self.index += 1
        self.pipeline.step(frame)
        obj = self.pipeline.objects[0]
        if obj.lost or obj.pose is None:
            return None
        # obj.pose maps seed camera coordinates into the current camera. The
        # single-view obj.init_pose is a bounding box, not a CAD origin.
        return self.pose(obs, obj.pose)

    def initialize(self, observation, target):
        """Start a fresh map and let the official segmenter prompt SAM 2 from the mask."""
        from point2pose.pipeline.modular_pipeline import ModularPipeline

        self.pipeline = None
        self.pipeline = ModularPipeline(self.config)
        self.index = 0
        pose = self._step(observation, seed_mask(observation, target))
        if pose is None:
            raise RuntimeError("Point2Pose could not initialize a tracked reference.")
        self.begin(observation)
        return pose

    def update(self, observation):
        """Keep the same upstream map and reference through loss and reacquisition."""
        self.advance(observation)
        was_lost = self.last_status.state == "lost"
        pose = self._step(observation)
        state = "recovered" if was_lost else "tracking"
        self.last_status = TrackingStatus("lost" if pose is None else state)
        return pose
