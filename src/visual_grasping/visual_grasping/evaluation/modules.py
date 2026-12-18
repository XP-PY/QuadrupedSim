"""Isolated selection and grasp-geometry probes. Never command the simulated arm."""

from dataclasses import replace
from pathlib import Path
from time import monotonic
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from ..configuration import load_config
from ..interfaces import TargetQuery, TargetSelected
from ..perception.geometry import estimate_target_bounds
from ..perception.grasp_generation import GRASP_GENERATORS
from ..perception.scene_obstacles import tabletop_target
from ..perception.target_selection import Sam3Selector
from ..perception.target_tracking import TargetPose
from ..perception.target_tracking.symmetry import equivalent_pose
from ..planning_execution.candidate_checks import foreground_clear, grasp_options
from ..sensors.gemini305 import Gemini305
from ..tool_geometry import library_directory, tool_dimensions
from .metrics import mask_metrics
from .protocol import mesh_key, scene_path
from .replay import comparison, viewer


CONFIG = Path("src/visual_grasping/config")


def selection_probe(selector, observation, query, truth, path):
    """Score a text-only query without passing the instance mask to the selector."""
    start = monotonic()
    phrase, ranked = selector.match(observation, query)
    outcome = "highest_score" if len(ranked) > 1 else "unique" if ranked else "miss"
    mask = ranked[0][1] if ranked else np.empty((0, 0), dtype=bool)
    elapsed = monotonic() - start
    metrics = mask_metrics(mask, truth)
    comparison(observation.rgb, observation.depth_m, mask, truth, path)
    return {"selection": outcome, "selection_seconds": elapsed, "matching_masks": len(ranked),
            "effective_text": phrase, "retried": phrase != query.text.strip(),
            "selection_score": ranked[0][0] if ranked else None, **metrics}


def geometry_probe(generator, config, tool, observation, truth):
    """Filter original grasps with a perfect visible mask, without IK or local refinement."""
    support = config["support_z_m"]
    if not np.any(truth & observation.valid_depth_mask):
        return {"candidates": 0, "feasible": 0, "reason": "no_visible_depth"}
    try:
        target = tabletop_target(observation, TargetSelected(image_mask=truth), support)
    except ValueError:
        return {"candidates": 0, "feasible": 0, "reason": "no_above_table_points"}
    selected = target.mask_for_points(observation)
    points = observation.scene_points_m
    center, _ = estimate_target_bounds(points[selected], support)
    start = monotonic()
    grasps = GRASP_GENERATORS[generator](config, tool).generate(target, observation)
    elapsed = monotonic() - start
    options = list(grasp_options(grasps, center, observation, tool, config))
    background = points[~selected]
    passed = sum(bool(foreground_clear(background, grasp.pose, pre, tool, support, opening))
                 for _, grasp, opening, pre in options)
    return {"candidates": len(grasps), "geometry_pass": len(options), "feasible": passed,
            "generation_seconds": elapsed}


def probe_layout(spec, layout, placements, camera, routes, directory, selection_only=False):
    """Yield independent segmentation and optional reference-input geometry measurements.

    Ground truth is used in the two explicitly labeled geometry probes only.
    The online generator receives visible points and no mesh identity.
    """
    path = scene_path(spec, layout)
    tool = tool_dimensions(ET.parse(path).getroot())
    pipeline = load_config(CONFIG / "tabletop.yaml")
    selector = Sam3Selector(pipeline)
    sensor = yaml.safe_load((CONFIG / "gemini305.yaml").read_text(encoding="utf-8"))
    tracking = yaml.safe_load(pipeline["tracking_config"].read_text(encoding="utf-8"))
    directory.mkdir(parents=True, exist_ok=True)
    with viewer(path) as review:
        for repeat, poses in enumerate(placements):
            drift = review.settle(poses)
            observation = review.observation()
            if camera == "gemini305":
                depth = Gemini305(sensor["gemini305"]).depth_mm(observation.depth_m, observation.intrinsics)
                observation = replace(observation, depth_m=depth.astype(np.float32) / 1000)
            masks = review.masks()
            for name, item in spec["layouts"][layout].items():
                if "query" not in item:
                    continue
                query = TargetQuery(text=item["query"]["text"], fallback_text=item["query"].get("fallback_text"))
                image = directory / f"{name}_{repeat:03d}.png"
                info = {"scene": spec["name"], "layout": layout, "repeat": repeat, "target": name,
                        "text": query.text, "drift_mm": drift, "camera_model": camera}
                try:
                    info.update(selection_probe(selector, observation, query, masks[name], image))
                except RuntimeError as error:
                    info["selection_error"] = str(error)
                if not selection_only:
                    for route in routes:
                        config = pipeline.copy()
                        generator = "graspgenx"
                        if route == "preset":
                            generator = "preset"
                            key = mesh_key(spec["collection"], name)
                            body = review.data.body(name)
                            actual = np.eye(4)
                            actual[:3, :3] = body.xmat.reshape(3, 3)
                            actual[:3, 3] = body.xpos
                            pose = TargetPose(observation.stamp_ns, observation.planning_frame, "mesh", actual)
                            symmetry = item.get("symmetry")
                            directory_root = library_directory(pipeline["preset"]["directory"], tool)
                            config.update(preset_seed=equivalent_pose(pose, symmetry), preset_object=key,
                                          preset_path=directory_root / f"{key}.yaml", preset_symmetry=symmetry,
                                          preset_position_tolerance_m=tracking["approach"]["position_tolerance_m"])
                        try:
                            metrics = geometry_probe(generator, config, tool, observation, masks[name])
                        except (RuntimeError, ValueError, OSError) as error:
                            metrics = {"error": str(error)}
                        info.update({f"{generator}_{key}": value for key, value in metrics.items()})
                yield info
