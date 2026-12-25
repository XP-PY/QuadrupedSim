"""Local search around reviewed TCPs when no original pick path is feasible."""

from dataclasses import replace
import math

import numpy as np
from scipy.spatial.transform import Rotation

from visual_grasping.tool_geometry import pad_center
from .candidate_checks import direct_grasp, grasp_options


def adjustments(options):
    """Yield one-axis TCP-local changes in a deterministic order and metric units."""
    for field in ("insertion_m", "lateral_m", "yaw_deg", "approach_delta_m"):
        step = options[field]
        if type(step) not in (int, float) or not math.isfinite(step) or step < 0:
            raise ValueError(f"Expected a nonnegative finite preset_refinement.{field}.")
        if step:
            yield {field: step}
            yield {field: -step}


def adjusted(grasp, change, tool):
    """Apply a TCP-local offset to the registered pose without changing its source."""
    pose = grasp.pose.copy()
    pose[:3, 3] += pose[:3, :3] @ np.array([
        0.0, change.get("lateral_m", 0.0), change.get("insertion_m", 0.0)
    ])
    pose[:3, :3] = pose[:3, :3] @ Rotation.from_euler(
        "z", change.get("yaw_deg", 0.0), degrees=True
    ).as_matrix()
    approach = grasp.approach_m + change.get("approach_delta_m", 0.0)
    if not (tool["min_gap_m"] < grasp.opening_m <= tool["max_gap_m"] and 0.005 <= approach <= 0.3):
        return None
    return replace(grasp, pose=pose, approach_m=approach)


class ContactCheck:
    """Test open-jaw insertion and bilateral reach against the registered CAD."""

    def __init__(self, mesh_spec, scene, tool, seed, check_axial_contacts=False):
        """Index the object mesh once per search without using simulated body poses."""
        import trimesh
        from visual_grasping.perception.target_tracking.foundationpose import load_mesh

        self.manager = trimesh.collision.CollisionManager()
        self.manager.add_object("target", load_mesh(mesh_spec, scene))
        self.object_from_planning = np.linalg.inv(seed.planning_from_reference)
        self.tool = tool
        self.check_axial_contacts = check_axial_contacts

    def intersects(self, pose, center, size):
        """Test a gripper-aligned box in mesh coordinates."""
        import trimesh

        transform = pose.copy()
        transform[:3, 3] += pose[:3, :3] @ center
        return self.manager.in_collision_single(trimesh.creation.box(extents=size), transform=transform)

    def feasible(self, grasp):
        """Check the same grasp at quarter turns when CAD spin is ignored automatically."""
        pose = self.object_from_planning @ grasp.pose
        if not self._feasible_at(pose, grasp.approach_m):
            return False
        if self.check_axial_contacts:
            # Rotate about the CAD origin, including any off-axis TCP translation.
            for turn in Rotation.from_euler("z", [90, 180, 270], degrees=True).as_matrix():
                rotated = pose.copy()
                rotated[:3] = turn @ pose[:3]
                if not self._feasible_at(rotated, grasp.approach_m):
                    return False
        return True

    def _feasible_at(self, pose, approach_m):
        """Require an unobstructed open sweep and a potential contact on both pads."""
        tool = self.tool
        opening = tool["max_gap_m"]
        finger = pad_center(tool, opening) - tool["mount_tcp_m"]
        size = np.array([tool["finger_width_m"], tool["finger_span_m"], tool["finger_depth_m"]])
        palm = tool["palm_center_m"] - tool["mount_tcp_m"]
        sweep = np.array([0.0, 0.0, approach_m])
        if self.intersects(pose, palm - sweep / 2, tool["palm_size_m"] + sweep):
            return False
        for sign in (-1, 1):
            center = finger + [sign * (opening + size[0]) / 2, 0, 0]
            if self.intersects(pose, center - sweep / 2, size + sweep):
                return False
            # Approximate the curved contact sweep in strips of at most 2 mm.
            width = (opening - tool["min_gap_m"]) / 2
            count = max(1, math.ceil(width / 0.002)) if tool.get("link_radius_m") else 1
            for i in range(count):
                gap = opening - (2 * i + 1) * width / count
                contact = pad_center(tool, gap) - tool["mount_tcp_m"]
                contact[0] += sign * gap / 2
                if self.intersects(pose, contact, [width / count, size[1], size[2]]):
                    break
            else:
                return False
        return True


def pick_options(candidates, center, observation, tool, config, scene, reasons, report, *, ranking=None):
    """Try originals first and lazily propose single-axis changes for live presets.

    The caller must still check non-target points and the entire MoveIt path.
    Stop at the originals when the best path meets the requested margins.
    Each yielded index identifies the original library row, including after a change.
    """
    options = config.get("preset_refinement", {})
    check = None
    axial = config.get("check_axial_contacts", False)
    if "preset_seed" in config and (options.get("enabled", False) or axial):
        try:
            check = ContactCheck(config["preset_mesh"], scene, tool, config["preset_seed"], axial)
        except (ImportError, ValueError) as error:
            raise RuntimeError(f"Cannot initialize CAD checks for preset refinement: {error}") from error
    for option in grasp_options(candidates, center, observation, tool, config, reasons=reasons):
        if check is not None and not check.feasible(option[1]):
            reasons.append(f"{option[0]}: blocked CAD sweep or missing opposing pad contact")
            continue
        yield (*option, None)
    if not options.get("enabled", False) or check is None or (ranking is not None and not ranking.allow_refinement()):
        return
    yield from refined_options(candidates, center, observation, tool, config, check, report)


def refined_options(candidates, center, observation, tool, config, check, report, excluded=()):
    """Try each signed offset on every eligible row until the caller finishes ranking."""
    options = config["preset_refinement"]
    stats = report["refinement"] = dict(attempts=0, geometry_rejected=0, contact_rejected=0)
    for change in adjustments(options):
        if direct_grasp(config) and "approach_delta_m" in change:
            continue
        for index, source in enumerate(candidates, 1):
            if index in excluded:
                continue
            stats["attempts"] += 1
            grasp = adjusted(source, change, tool)
            if grasp is None:
                stats["geometry_rejected"] += 1
                continue
            option = next(grasp_options([grasp], center, observation, tool, config), None)
            if option is None:
                stats["geometry_rejected"] += 1
                continue
            # A direct grasp constrains only the terminal guide. Use its actual
            # length for both CAD checks and the candidate passed to planning.
            grasp = option[1]
            if not check.feasible(grasp):
                stats["contact_rejected"] += 1
                continue
            yield index, grasp, option[2], option[3], change
