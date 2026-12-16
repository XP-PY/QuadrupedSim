"""Verify FoundationPose using Human2Sim2Robot's projected-mask IoU test.

Reference: tylerlum/FoundationPose, fp_evaluator_ros_node.py at 8732cd8.
The pose estimator and video segmenter share the initial selection. A
drifting mesh must never supply a new prompt to the video segmenter.
"""

import numpy as np
import torch


class MaskVerifier:
    """Propagate a SAM 3 seed with SAM 2.1 and compare against the current CAD view."""

    def __init__(self, settings, checkpoint):
        """Load the streaming predictor and configure capture-time recovery limits."""
        from sam2.build_sam import build_sam2_camera_predictor

        self.min_iou = float(settings["min_iou"])
        self.min_pixels = int(settings["min_depth_pixels"])
        self.mismatch_ns = round(float(settings["mismatch_s"]) * 1e9)
        self.retry_ns = round(float(settings["retry_s"]) * 1e9)
        if not (0 < self.min_iou <= 1 and self.min_pixels >= 4
                and self.mismatch_ns >= 0 and self.retry_ns > 0):
            raise ValueError("Invalid mask overlap, depth support or recovery timing.")
        if checkpoint is None or not checkpoint.is_file():
            raise FileNotFoundError("Run setup_tracking.sh foundationpose to install SAM 2.1.")
        # Avoid importing Point2Pose's Python 3.11 hole-filling extension in Python 3.10.
        self.predictor = build_sam2_camera_predictor(
            "configs/sam2.1/sam2.1_hiera_s.yaml", str(checkpoint), apply_postprocessing=False
        )

    def initialize(self, rgb, mask):
        """Discard the previous video memory and prompt frame zero with the selected mask."""
        self.shape = mask.shape
        self.mismatch_start = None
        self.retry_after = 0
        # The pose refiner changes PyTorch's global default tensor type to CUDA.
        # SAM 2 expects its RGB normalization tensors on the CPU before upload.
        with torch.device("cpu"), torch.autocast("cuda", dtype=torch.bfloat16):
            # load_first_frame replaces the memory but leaves this counter unchanged.
            self.predictor.frame_idx = 0
            self.predictor.load_first_frame(rgb)
            self.predictor.add_new_mask(frame_idx=0, obj_id=1, mask=mask)

    def observe(self, rgb):
        """Return the selected instance's binary mask at the current image resolution."""
        if rgb.shape[:2] != self.shape:
            raise ValueError("Initialize a new mask stream after changing the image size.")
        with torch.device("cpu"), torch.autocast("cuda", dtype=torch.bfloat16):
            _, logits = self.predictor.track(rgb)
            return (logits[0, 0] > 0).cpu().numpy()

    @staticmethod
    def overlap(estimator, obs, mask):
        """Render the centered mesh in the optical frame and measure silhouette IoU."""
        from Utils import nvdiffrast_render

        # pose_last is in the centered mesh frame, just like mesh_tensors.
        # The public registration result includes an extra mesh-origin offset.
        height, width = obs.depth_m.shape
        _, depth, _ = nvdiffrast_render(
            K=obs.intrinsics, H=height, W=width, glctx=estimator.glctx,
            ob_in_cams=estimator.pose_last.reshape(1, 4, 4),
            mesh_tensors=estimator.mesh_tensors, extra={},
        )
        projected = (depth[0] > 0).cpu().numpy()
        if projected.shape != mask.shape:
            raise ValueError("CAD and video masks must have identical dimensions.")
        union = np.count_nonzero(projected | mask)
        # An empty view provides no evidence for a pose, even if both masks agree.
        return np.count_nonzero(projected & mask) / union if union else 0.0

    def lost(self, stamp_ns, matches):
        """Confirm loss after persistent disagreement; clear the timer on a match."""
        if matches:
            self.mismatch_start = None
            return False
        if self.mismatch_start is None:
            self.mismatch_start = stamp_ns
        return stamp_ns - self.mismatch_start >= self.mismatch_ns
