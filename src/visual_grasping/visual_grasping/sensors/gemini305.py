"""Approximate aligned stereo depth from an ideal MuJoCo color-view Z buffer.

The model uses disparity error propagation and separate edge and area dropouts.
See docs/robots/gemini305/simulation.md for references and calibration limits.
"""

import math

import numpy as np
from scipy.ndimage import maximum_filter, uniform_filter


class Gemini305:
    """Apply a seeded, depth-dependent error model in the color optical frame."""

    def __init__(self, config):
        """Validate SI units and start a reproducible noise sequence.

        Args:
            config: The gemini305 section of the camera YAML.
        """
        for key in ("baseline_m", "min_depth_m", "max_depth_m", "edge_jump_m",
                    "disparity_std_px_at_1280", "latency_ms", "dropout", "block_dropout"):
            value = config[key]
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError(f"Expected a finite nonnegative gemini305.{key}.")
        for key in ("edge_radius_px", "block_size_px", "seed"):
            if type(config[key]) is not int or config[key] < 0:
                raise ValueError(f"Expected a nonnegative integer for gemini305.{key}.")
        if not 0 < config["min_depth_m"] < config["max_depth_m"] <= 65.535:
            raise ValueError("Invalid depth interval for unsigned millimeters.")
        if not config["baseline_m"] or not config["block_size_px"]:
            raise ValueError("Stereo baseline and dropout block size must be positive.")
        if max(config["dropout"], config["block_dropout"]) > 1:
            raise ValueError("Dropout probabilities must be between zero and one.")
        fov = config["depth_fov_deg"]
        if (not isinstance(fov, (list, tuple)) or len(fov) != 2
                or not all(type(angle) in (float, int) and 0 < angle < 180 for angle in fov)):
            raise ValueError("Expected horizontal and vertical depth FOV in degrees.")
        self.config = dict(config)
        self.rng = np.random.default_rng(config["seed"])
        self.latency_ns = round(config["latency_ms"] * 1e6)

    def depth_mm(self, depth_m, intrinsics):
        """Convert a registered depth frame to a noisy millimeter image.

        Args:
            depth_m: H x W positive axial depths in meters, never modified.
            intrinsics: 3 x 3 pinhole calibration for this RGB image.

        Returns:
            H x W uint16 depth with zero for invalid measurements.
        """
        c = self.config
        z = np.asarray(depth_m, dtype=np.float32)
        h, w = z.shape
        k = np.asarray(intrinsics).reshape(3, 3)
        fx, fy = k[0, 0], k[1, 1]
        if not np.isfinite(k).all() or min(fx, fy) <= 0:
            raise ValueError("Invalid pinhole calibration for Gemini 305.")
        valid = np.isfinite(z) & (z >= c["min_depth_m"]) & (z <= c["max_depth_m"])
        # The RGB view extends beyond the nominal common stereo coverage.
        tx, ty = np.tan(np.radians(c["depth_fov_deg"]) / 2)
        valid &= np.abs(np.arange(w) - k[0, 2]) <= fx * tx
        valid &= np.abs(np.arange(h)[:, None] - k[1, 2]) <= fy * ty
        z = np.where(valid, z, np.float32(0))
        radius = c["edge_radius_px"]
        if radius:
            # Mark both sides of depth jumps, never wrapping image borders.
            edge = np.zeros_like(valid)
            dx = np.abs(np.diff(z, axis=1)) > c["edge_jump_m"]
            dy = np.abs(np.diff(z, axis=0)) > c["edge_jump_m"]
            edge[:, 1:] |= dx
            edge[:, :-1] |= dx
            edge[1:] |= dy
            edge[:-1] |= dy
            if radius > 1:
                edge = maximum_filter(edge, size=2 * radius - 1)
            valid &= ~edge
        if c["dropout"]:
            valid &= self.rng.random(z.shape, dtype=np.float32) >= c["dropout"]
        if c["block_dropout"]:
            # Offset the grid each frame to avoid stationary seams.
            size = c["block_size_px"]
            y, x = self.rng.integers(size, size=2)
            blocks = self.rng.random(((h + y - 1) // size + 1, (w + x - 1) // size + 1))
            valid &= blocks[(np.arange(h) + y)[:, None] // size,
                            (np.arange(w) + x) // size] >= c["block_dropout"]
        if c["disparity_std_px_at_1280"]:
            # z = fx * baseline / disparity. Scale disparity noise with pixel density.
            sigma_d = c["disparity_std_px_at_1280"] * w / 1280
            noise = self.rng.standard_normal(z.shape, dtype=np.float32)
            # The mean of nine independent samples has one third of the input std.
            noise = uniform_filter(noise, size=3) * 3
            z += noise * z * z * (sigma_d / (fx * c["baseline_m"]))
            valid &= (z >= c["min_depth_m"]) & (z <= c["max_depth_m"])
        z[~valid] = 0
        return np.rint(z * 1000).astype(np.uint16)
