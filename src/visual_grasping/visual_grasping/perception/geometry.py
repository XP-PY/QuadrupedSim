"""Derive the tabletop target bounds from its visible points."""

import numpy as np


def estimate_target_bounds(points_m: np.ndarray, support_z_m: float) -> tuple[np.ndarray, np.ndarray]:
    """Estimate an axis-aligned envelope using the known support height.

    Args:
        points_m: Nonempty N x 3 target points in the planning frame, in meters.
        support_z_m: Support surface height in the same frame, in meters.

    Returns:
        The XYZ center and full XYZ extents of the envelope, both in meters.
    """
    lower, upper = np.quantile(points_m, [0.004, 0.996], axis=0)
    lower[2] = support_z_m + 0.001
    return 0.5 * (lower + upper), np.maximum(upper - lower, 0.008)
