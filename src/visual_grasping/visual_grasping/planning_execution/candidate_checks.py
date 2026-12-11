"""Validate candidate geometry before motion planning."""

from dataclasses import replace
import itertools

import numpy as np


def offset(pose, delta):
    """Translate a copy of the pose by a vector in its reference frame."""
    result = pose.copy()
    result[:3, 3] += delta
    return result


def grasp_options(candidates, target_center_m, observation, tool, config):
    """Yield candidate poses and approach starts whose conventions are usable."""
    def priority(entry):
        """Account for support geometry when ordering model candidates."""
        _, grasp = entry
        return grasp.score + config["overhead_preference_weight"] * max(0.0, -grasp.pose[2, 2])

    ranked = sorted(enumerate(candidates, start=1), key=priority, reverse=True)
    for index, candidate in ranked:
        if (candidate.frame != observation.planning_frame or
                candidate.stamp_ns != observation.stamp_ns):
            raise ValueError("A grasp candidate has an inconsistent frame or capture stamp.")
        opening = tool["max_gap_m"] if candidate.opening_m is None else candidate.opening_m
        if not tool["min_gap_m"] <= opening <= tool["max_gap_m"]:
            continue
        pose = candidate.pose
        approach_axis = pose[:3, 2]
        if approach_axis[2] < -0.85:
            # For a near-vertical grasp, center the short finger span on the
            # observed object footprint while retaining the predicted orientation.
            centering = np.r_[target_center_m[:2] - pose[:2, 3], 0.0]
            if np.linalg.norm(centering) > config["maximum_centering_adjustment_m"]:
                continue
            pose = offset(pose, centering)
        finger_center = tool["finger_sweep_center_m"] - tool["mount_tcp_m"]
        half = (opening / 2 + tool["finger_width_m"], tool["finger_span_m"] / 2,
                tool["finger_depth_m"] / 2)
        corners = np.asarray(list(itertools.product(*[(-x, x) for x in half])))
        lowest = np.min((corners + finger_center) @ pose[2, :3] + pose[2, 3])
        margin = config["support_z_m"] + config["finger_support_clearance_m"]
        if approach_axis[2] < -0.65:
            # Bring the grasp into useful finger contact while preserving the model's
            # approach angle and clearance from the known support surface.
            adjustment = (margin - lowest) / approach_axis[2]
            limit = config["maximum_insertion_adjustment_m"]
            delta = np.clip(adjustment, -limit, limit) * approach_axis
            pose = offset(pose, delta)
            lowest += delta[2]
        if lowest < config["support_z_m"] + 0.002:
            continue
        grasp = replace(candidate, pose=pose)
        yield index, grasp, opening, offset(pose, -config["approach_m"] * approach_axis)


def foreground_clear(points, pose, pregrasp, tool, support_z):
    """Check the open jaw approach against observed non-target points."""
    nearest = np.minimum(pose[:3, 3], pregrasp[:3, 3]) - 0.10
    furthest = np.maximum(pose[:3, 3], pregrasp[:3, 3]) + 0.10
    # MoveIt represents the known support plane. Keep observed obstacles above it.
    nearby = points[np.all((points > nearest) & (points < furthest), axis=1)
                    & (points[:, 2] > support_z + 0.006)
                    & (points[:, 2] < support_z + 0.095)]
    if not len(nearby):
        return True
    # Check the two pad boxes with a small margin. Sparse leftover depth pixels
    # near a segment boundary are tolerated and static geometry remains in MoveIt.
    rotation = pose[:3, :3]
    pad_center = tool["finger_sweep_center_m"] - tool["mount_tcp_m"]
    for fraction in np.linspace(0, 1, 8):
        center = (1 - fraction) * pregrasp[:3, 3] + fraction * pose[:3, 3]
        relative = (nearby - center) @ rotation - pad_center
        inside = (
            (np.abs(np.abs(relative[:, 0]) - tool["max_gap_m"] / 2 - tool["finger_width_m"] / 2)
             < tool["finger_width_m"] / 2 + 0.002)
            & (np.abs(relative[:, 1]) < tool["finger_span_m"] / 2 + 0.002)
            & (np.abs(relative[:, 2]) < tool["finger_depth_m"] / 2 + 0.002)
        )
        if np.count_nonzero(inside) >= 8:
            return False
    return True


