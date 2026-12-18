"""Estimate tabletop collision boxes from one segmented RGB-D observation."""

import numpy as np
from scipy.ndimage import label

from visual_grasping.interfaces import TargetSelected
from visual_grasping.perception.geometry import estimate_target_bounds


SUPPORT_MARGIN_M = 0.003


def tabletop_target(observation, target, support_z_m):
    """Remove support pixels included in an image segmentation at object edges.

    The returned mask keeps the original pixel correspondence for generators
    that use the RGB image. Point-only selectors already filter the support.
    """
    if target.image_mask is None:
        return target
    points = observation.scene_points_m
    mask = target.mask_for_points(observation) & (points[:, 2] > support_z_m + SUPPORT_MARGIN_M)
    if not mask.any():
        raise ValueError("The selected mask has no points above the support surface.")
    image_mask = np.zeros_like(target.image_mask)
    image_mask[observation.valid_depth_mask] = mask
    return TargetSelected(image_mask=image_mask)


def registered_target(observation, pose, support_z_m, tolerance_m, surface_mask):
    """Reclassify all observed points against the registered object surface.

    Args:
        observation: Initial RGB-D observation with points in the planning frame.
        pose: Object-to-planning transform estimated from this same frame.
        support_z_m: Support plane height in meters.
        tolerance_m: Maximum unsigned distance to a CAD triangle in meters.
        surface_mask: Callable accepting object-local XYZ points and the tolerance.

    Returns:
        A new target with an image mask aligned to the original valid depth samples.

    Raises:
        ValueError: The registration does not correspond to the supplied observation.
        RuntimeError: The registered surface has no measured support.
    """
    if (pose.reference != "mesh" or pose.stamp_ns != observation.stamp_ns
            or pose.frame != observation.planning_frame):
        raise ValueError("CAD registration and observation must share a frame and timestamp.")
    points = observation.scene_points_m
    transform = pose.planning_from_reference
    if not np.isfinite(transform).all():
        raise ValueError("CAD registration contains a non-finite transform.")
    # Use the same support exclusion as the initial segmentation. Reconsider
    # both missed target pixels and unrelated points inside the initial mask.
    above = points[:, 2] > support_z_m + SUPPORT_MARGIN_M
    local = (points[above] - transform[:3, 3]) @ transform[:3, :3]
    mask = np.zeros(len(points), dtype=bool)
    if len(local):
        matched = surface_mask(local, tolerance_m)
        if matched.shape != (len(local),) or matched.dtype != np.bool_:
            raise ValueError("CAD surface labels do not match the query points.")
        mask[above] = matched
    if not mask.any():
        raise RuntimeError("No observed points match the registered CAD surface.")
    image = np.zeros_like(observation.valid_depth_mask)
    image[observation.valid_depth_mask] = mask
    return TargetSelected(image_mask=image)


def obstacle_boxes(non_target_points_m, center_m, size_m, config, *, registered=False):
    """Group visible non-target footprints into padded boxes resting on the table.

    Args:
        non_target_points_m: N x 3 observed points outside the selected mask.
        center_m: Estimated target center in planning-frame XYZ meters.
        size_m: Target box dimensions in meters along the planning axes.
        config: Loaded task parameters. The workspace excludes the wrist and table.
        registered: Preserve residual clusters inside the target bounds when
            the CAD surface has already separated the object from its surroundings.

    Returns:
        Pairs of XYZ centers and full dimensions in meters in the planning frame.
        Legacy configurations without an obstacle workspace return no boxes.
    """
    if "obstacle_workspace_m" not in config:
        return []
    bounds = np.asarray(config["obstacle_workspace_m"], dtype=float)
    cell = float(config["obstacle_cell_m"])
    minimum = int(config["obstacle_minimum_points"])
    padding = float(config["obstacle_padding_m"])
    support = float(config["support_z_m"])
    if (bounds.shape != (2, 3) or not np.isfinite(bounds).all()
            or not np.isfinite([cell, padding, support]).all()
            or not np.all(bounds[1] > bounds[0]) or bounds[0, 2] <= support
            or cell <= 0 or minimum < 1 or padding < 0):
        raise ValueError("Invalid scene obstacle workspace or clustering parameters.")
    points = non_target_points_m
    points = points[np.all((points >= bounds[0]) & (points < bounds[1]), axis=1)]
    if not len(points):
        return []

    # Project onto the support plane so that disconnected visible sides of
    # one object can share a footprint without requiring a dense 3-D grid.
    cells = np.floor((points[:, :2] - bounds[0, :2]) / cell).astype(int)
    occupied = np.zeros(cells.max(axis=0) + 1, dtype=bool)
    occupied[tuple(cells.T)] = True
    components, _ = label(occupied, structure=np.ones((3, 3), dtype=bool))
    labels = components[tuple(cells.T)]
    boxes = []
    for index in np.flatnonzero(np.bincount(labels) >= minimum):
        cluster = points[labels == index]
        center, size = estimate_target_bounds(cluster, support)
        # Small mask remnants inside the selected footprint must not turn the
        # grasped object into an obstacle that stays behind during the lift.
        if not registered and np.all(np.abs(center - center_m) + size / 2 <= size_m / 2 + cell):
            continue
        center[2] += padding / 2
        size += np.array([2 * padding, 2 * padding, padding])
        boxes.append((center, size))
    return boxes
