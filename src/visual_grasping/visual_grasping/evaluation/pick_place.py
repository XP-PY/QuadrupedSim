"""Seeded BinsArena resets and end-of-episode scoring for the Nova 5."""

import json
import math
from pathlib import Path

import numpy as np

from .protocol import base_frame_poses, bin_boxes, placement_xy, poses_for


ZONES = {"milk": 0, "bread": 1, "cereal": 2, "can": 3}
MODES = ("targeted", "single", "random_single", "sort")
SAMPLING = ("jitter", "fixed", "random")


def configure(spec, mode, sampling, seed, target=None):
    """Validate PickPlace options and record the effective sampler in the protocol."""
    settings = spec["evaluation"]
    sampling = sampling or ("jitter" if mode == "targeted" else "random")
    if seed is not None and seed < 0:
        raise ValueError("Expected a nonnegative --seed.")
    if mode not in MODES or sampling not in SAMPLING:
        raise ValueError("Unsupported benchmark mode or sampling method.")
    if "arena" not in spec:
        if mode != "targeted":
            raise ValueError("Single-object modes and sorting require robosuite_pick_place.")
        if sampling == "random":
            bounds = np.asarray(settings.get("random_bounds_m"), dtype=float)
            gap = settings.get("minimum_gap_m", -1)
            if (bounds.shape != (2, 2) or not np.isfinite(bounds).all() or np.any(bounds[1] <= bounds[0])
                    or not math.isfinite(gap) or gap < 0):
                raise ValueError("Random tabletop layouts require valid bounds and clearance.")
            if any(set(item["query"]) != {"text"} for group in spec["layouts"].values()
                   for item in group.values() if "query" in item):
                raise ValueError("Random trials require text-only prompts.")
    else:
        if mode == "sort" and target:
            raise ValueError("Continuous sorting requires all four targets. Remove --target.")
        if mode == "random_single" and target is not None:
            raise ValueError("Random single-object draws cannot use --target. Use --mode single for a fixed class.")
        if target and target not in ZONES:
            raise ValueError(f"Unknown PickPlace target: {target}.")
        radii = settings.get("radius_m", {})
        text_only = sampling == "random" or mode in ("random_single", "sort")
        for objects in spec["layouts"].values():
            if {k: obj.get("zone") for k, obj in objects.items()} != ZONES:
                raise ValueError("PickPlace requires the four original object-to-zone assignments.")
            for name, item in objects.items():
                if not 0 < radii.get(name, 0) < 0.145:
                    raise ValueError(f"Invalid PickPlace sampling radius for {name}.")
                if text_only and set(item.get("query", {})) != {"text"}:
                    raise ValueError("Random trials and sorting require a text-only query for every object.")
    settings.update(mode=mode, sampling=sampling, seed=settings["seed"] if seed is None else seed)


def random_single_targets(spec, layout, repetitions):
    """Draw one independent, uniformly distributed PickPlace class per reset.

    Use the original zone order and a separate random stream so changing the
    placement sampler, route or available grasp libraries cannot change the draws.
    """
    seed = spec["evaluation"]["seed"]
    index = list(spec["layouts"]).index(layout)
    stream = np.random.SeedSequence([seed, index], spawn_key=(1,))
    rng = np.random.default_rng(stream)
    return rng.choice(tuple(ZONES), size=repetitions, replace=True).tolist()


def floor_center(scene, name):
    """Return the bin body origin in the Nova 5 base frame, below its support surface."""
    for key, center, _ in bin_boxes(scene):
        if key == name + "_floor":
            return center
    raise ValueError(f"Missing floor for {name}.")


def half_zone(scene):
    """Recover a quadrant's XY half-extents from the two opposite goal markers."""
    return (placement_xy(scene, 3) - placement_xy(scene, 0)) / 2


def tabletop_poses(spec, layout, rng):
    """Pack uniformly rotated scans inside the tabletop crop without sampling on perception.

    Use conservative yaw-dependent XY bounding boxes from the centered assets.
    Retry a whole packing if an earlier placement blocks the remaining scans.
    """
    settings = spec["evaluation"]
    lower, upper = np.asarray(settings["random_bounds_m"])
    gap = settings["minimum_gap_m"]
    sizes = {}
    for key in spec["layouts"][layout]:
        path = Path("sim/objects") / spec["collection"] / key / "metadata.json"
        meta = json.loads(path.read_text(encoding="utf-8"))
        size = np.asarray(meta["size_m"][:2], dtype=float)
        if (meta["sha256"] != spec["assets"]["objects"][key]["sha256"] or size.shape != (2,)
                or not np.isfinite(size).all() or np.any(size <= 0)):
            raise ValueError(f"Invalid footprint metadata for {key}.")
        sizes[key] = size
    for _ in range(64):
        placed = {}
        for key in sorted(sizes, key=lambda name: -np.prod(sizes[name])):
            for _ in range(160):
                yaw = rng.uniform(0, 360)
                cosine, sine = np.abs([np.cos(np.deg2rad(yaw)), np.sin(np.deg2rad(yaw))])
                half = np.array([[cosine, sine], [sine, cosine]]) @ sizes[key] / 2
                if np.any(lower + half >= upper - half):
                    continue
                xy = rng.uniform(lower + half, upper - half)
                if all(np.any(np.abs(xy - other) >= half + radius + gap)
                       for other, radius, _ in placed.values()):
                    placed[key] = (xy, half, yaw)
                    break
            else:
                break
        if len(placed) == len(sizes):
            return {key: [*placed[key][0].tolist(), float(placed[key][2])] for key in sizes}
    raise ValueError(f"Cannot pack scans into the workspace for {layout}.")


def reset_poses(spec, layout, repeat, scene, single=None):
    """Sample one reproducible layout, optionally parking distractors on the room floor.

    The four objects share a seed across routes and modes. No visibility, model
    output, or reachability test can reject a randomly drawn episode.

    Returns:
        Base-frame [x, y, yaw_deg] per body, with an optional absolute Z for
        parked bodies outside the work area. All distances are in meters.
    """
    settings = spec["evaluation"]
    sampling = settings.get("sampling", "jitter")
    if sampling == "random":
        rng = np.random.default_rng([settings["seed"], list(spec["layouts"]).index(layout), repeat])
        if "arena" not in spec:
            return base_frame_poses(spec, tabletop_poses(spec, layout, rng))
        center = floor_center(scene, "bin1")[:2]
        extent = 2 * half_zone(scene) - 0.05
        radii = settings["radius_m"]
        poses = {}
        for name in ZONES:
            limit = extent - radii[name]
            for _ in range(5000):
                xy = center + rng.uniform(-limit, limit)
                yaw = rng.uniform(0.0, 360.0)
                if all(np.linalg.norm(xy - pose[:2]) > radii[name] + radii[key]
                       for key, pose in poses.items()):
                    poses[name] = [*xy.tolist(), float(yaw)]
                    break
            else:
                raise ValueError(f"Cannot place {name} without an overlap in episode {repeat}.")
    else:
        poses = base_frame_poses(spec, poses_for(spec, layout, 0 if sampling == "fixed" else repeat))
    if single is not None:
        if single not in poses:
            raise ValueError(f"Unknown single target: {single}.")
        arena = scene.find("worldbody/body[@name='robosuite_arena']")
        floor = arena.find("geom[@name='floor']")
        floor_z = float(arena.get("pos").split()[2]) + float(floor.get("pos").split()[2])
        for index, name in enumerate(ZONES):
            if name != single:
                body = scene.find(f"worldbody/body[@name='{name}']")
                # The wrist sees the nearby floor beyond the bin. Park behind the arm.
                poses[name] = [-1.5, -0.6 + 0.3 * index, 0.0, floor_z + float(body.get("pos").split()[2])]
    return poses


def bin_scores(scene, positions, tcp):
    """Test simultaneous quadrant occupancy and release using measured base-frame XYZ."""
    center = floor_center(scene, "bin2")
    half = half_zone(scene)
    scores = {}
    # Ignore floating-point noise from translating the original arena to the robot frame.
    epsilon = 1e-10
    for name, xyz in positions.items():
        xy = placement_xy(scene, ZONES[name])
        inside = (np.all(np.abs(np.subtract(xyz[:2], xy)) < half - epsilon)
                  and center[2] + epsilon < xyz[2] < center[2] + 0.1 - epsilon)
        distance = float(np.linalg.norm(np.subtract(tcp, xyz)))
        released = 1.0 - math.tanh(10.0 * distance) < 0.6
        scores[name] = {"inside": bool(inside), "tcp_distance_m": distance,
                        "released": released, "in_bin": bool(inside and released)}
    return scores


def episode_metrics(steps, names, final):
    """Score all requested bodies from one final sample, independently of past occupancy."""
    available = bool(steps) and all(step["status"] == "scored" for step in steps) and set(names) <= final.keys()
    correct = [name for name in names if available and final[name]["in_bin"]]
    done = {step["target"] for step in steps if step["success"]}
    solved = available and len(correct) == len(names)
    return {
        "status": "scored" if available else "unavailable",
        "attempts": len(steps), "required": len(names),
        "in_bins": len(correct) if available else None,
        "remaining": [name for name in names if name not in correct] if available else None,
        "bin_success": solved,
        "strict_success": solved and done == set(names) and not any(step["disturbances"] for step in steps),
    }


def episode_summary(episodes):
    """Keep the number of full tasks distinct from individual grasp attempts."""
    scored = [row for row in episodes if row["status"] == "scored"]
    count = len(scored)
    bins = sum(row["bin_success"] for row in scored)
    strict = sum(row["strict_success"] for row in scored)
    return {"recorded": len(episodes), "scored": count, "unavailable": len(episodes) - count,
            "in_bins": sum(row["in_bins"] for row in scored), "required": sum(row["required"] for row in scored),
            "bin_successes": bins, "bin_success_rate": bins / count if count else None,
            "strict_successes": strict, "strict_success_rate": strict / count if count else None}
