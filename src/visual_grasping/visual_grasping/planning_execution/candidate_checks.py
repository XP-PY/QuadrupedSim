"""Validate candidate geometry before motion planning."""

from dataclasses import replace
import math

import numpy as np

from visual_grasping.tool_geometry import pad_center, position_for_gap


def offset(pose, delta):
    """Translate a copy of the pose by a vector in its reference frame."""
    result = pose.copy()
    result[:3, 3] += delta
    return result


def lowest_finger_z(pose, opening, tool):
    """Minimize the lower pad corner over the actual symmetric closing stroke.

    On the four-bar linkage the variable part of height is proportional to
    Rzz*cos(theta) - abs(Rzx)*sin(theta). Check the minimum on the reachable
    arc and its endpoints. A linear jaw reaches its minimum at maximum width.
    """
    x, _, z = pose[2, :3]
    radius = tool.get("link_radius_m", 0.)
    gaps = [opening]
    if radius:
        low = tool["open_angle_rad"] - position_for_gap(tool, tool["min_gap_m"])
        high = tool["open_angle_rad"] - position_for_gap(tool, opening)
        theta = math.atan2(abs(x), -z)
        gaps.append(tool["min_gap_m"])
        if low < theta < high:
            gaps.append(tool["max_gap_m"] - 2 * radius * (
                math.sin(tool["open_angle_rad"]) - math.sin(theta)))
    heights = []
    for gap in gaps:
        center = pad_center(tool, gap) - tool["mount_tcp_m"]
        half = (gap / 2 + tool["finger_width_m"], tool["finger_span_m"] / 2,
                tool["finger_depth_m"] / 2)
        heights.append(pose[2, 3] + pose[2, :3] @ center - abs(pose[2, :3]) @ half)
    return min(heights)


def direct_grasp(config):
    """Select a single continuous path only for the configured IK-MPC strategy."""
    return (config.get("control_strategy") == "ik_interp_mpc"
            and config["ik_interp_mpc"].get("direct_grasp", False))


def axial_pad_margin(pose, planning_from_object, span_m):
    """Measure the finger pad margin at the TCP plane for an end-on cylinder grasp.

    Args:
        pose: TCP transform in the planning frame, with local Y along the pad span.
        planning_from_object: Registered CAD frame with Z along the symmetry axis.
        span_m: Full contact pad width in meters.

    Returns:
        Signed distance from the projected axis to the nearest pad edge in
        meters. Returns None for side grasps where this test does not apply.
    """
    axis = planning_from_object[:3, 2]
    approach = pose[:3, 2]
    cosine = float(axis @ approach)
    if abs(cosine) < 0.85:
        return None
    # Intersect the CAD axis with the plane through the TCP normal to approach.
    delta = pose[:3, 3] - planning_from_object[:3, 3]
    radial = delta - axis * float(delta @ approach) / cosine
    return span_m / 2 - abs(float(radial @ pose[:3, 1]))


def grasp_options(candidates, target_center_m, observation, tool, config, *, reasons=None):
    """Validate proposed widths but always plan the approach with fully open jaws."""
    def priority(entry):
        """Account for support geometry when ordering model candidates."""
        index, grasp = entry
        if grasp.source == "preset":
            return -index
        return grasp.score + config["overhead_preference_weight"] * max(0.0, -grasp.pose[2, 2])

    ranked = sorted(enumerate(candidates, start=1), key=priority, reverse=True)
    for index, candidate in ranked:
        if (candidate.frame != observation.planning_frame or
                candidate.stamp_ns != observation.stamp_ns):
            raise ValueError("A grasp candidate has an inconsistent frame or capture stamp.")
        opening = tool["max_gap_m"]
        # A model's width can rule out an infeasible grasp, but does not command the jaws.
        if candidate.opening_m is not None and not tool["min_gap_m"] <= candidate.opening_m <= opening:
            if reasons is not None:
                reasons.append(f"{index}: opening is outside the jaw limits")
            continue
        if direct_grasp(config):
            # The stored standoff is not a waypoint on a single-goal path.
            candidate = replace(candidate, approach_m=config["ik_interp_mpc"]["terminal_distance_m"])
        pose = candidate.pose
        approach_axis = pose[:3, 2]
        if candidate.source == "preset":
            # Preserve the object-relative TCP and approach selected during library creation.
            if candidate.approach_m is None or not 0.005 <= candidate.approach_m <= 0.3:
                raise ValueError("The preset candidate lacks a valid approach distance.")
            if config.get("preset_symmetry") == "axial":
                origin = config["preset_seed"].planning_from_reference
                margin = axial_pad_margin(pose, origin, tool["finger_span_m"])
                if margin is not None and margin < config["preset_position_tolerance_m"]:
                    if reasons is not None:
                        reasons.append(f"{index}: axial pad margin is {margin * 1000:.1f} mm")
                    continue
            height = lowest_finger_z(pose, opening, tool) - config["support_z_m"]
            if height >= 0.002:
                yield index, candidate, opening, offset(pose, -candidate.approach_m * approach_axis)
            elif reasons is not None:
                reasons.append(f"{index}: finger clearance above support is {height * 1000:.1f} mm")
            continue
        if approach_axis[2] < -0.85:
            # For a near-vertical grasp, center the short finger span on the
            # observed object footprint while retaining the predicted orientation.
            centering = np.r_[target_center_m[:2] - pose[:2, 3], 0.0]
            if np.linalg.norm(centering) > config["maximum_centering_adjustment_m"]:
                if reasons is not None:
                    reasons.append(f"{index}: centering would require {np.linalg.norm(centering) * 1000:.1f} mm")
                continue
            pose = offset(pose, centering)
        lowest = lowest_finger_z(pose, opening, tool)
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
            if reasons is not None:
                clearance = (lowest - config["support_z_m"]) * 1000
                reasons.append(f"{index}: finger clearance above support is {clearance:.1f} mm")
            continue
        grasp = replace(candidate, pose=pose)
        yield index, grasp, opening, offset(pose, -(candidate.approach_m if direct_grasp(config) else config["approach_m"]) * approach_axis)


def foreground_clear(points, pose, pregrasp, tool, support_z, opening_m=None):
    """Check the approach at the proposed jaw opening against non-target points."""
    gap = tool["max_gap_m"] if opening_m is None else opening_m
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
    pad_offset = pad_center(tool, gap) - tool["mount_tcp_m"]
    for fraction in np.linspace(0, 1, 8):
        center = (1 - fraction) * pregrasp[:3, 3] + fraction * pose[:3, 3]
        relative = (nearby - center) @ rotation - pad_offset
        inside = (
            (np.abs(np.abs(relative[:, 0]) - gap / 2 - tool["finger_width_m"] / 2)
             < tool["finger_width_m"] / 2 + 0.002)
            & (np.abs(relative[:, 1]) < tool["finger_span_m"] / 2 + 0.002)
            & (np.abs(relative[:, 2]) < tool["finger_depth_m"] / 2 + 0.002)
        )
        if np.count_nonzero(inside) >= 8:
            return False
    return True
