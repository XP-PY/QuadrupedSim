"""Adapt XYZ endpoints to the original PCT planner's XY and slice-index API."""

from copy import deepcopy
from math import isfinite
from pathlib import Path
import pickle
import sys

import numpy as np
import yaml


def load_settings(path):
    """Validate the two upstream planner knobs and the D1 endpoint conversion."""
    settings = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(settings, dict) or settings.keys() != {"planner", "adapter"}:
        raise ValueError("Expected original PCT planner and adapter sections.")
    planner, adapter = settings["planner"], settings["adapter"]
    if not isinstance(planner, dict) or planner.keys() != {"use_quintic", "max_heading_rate"}:
        raise ValueError("Expected use_quintic and max_heading_rate.")
    if not isinstance(adapter, dict) or adapter.keys() != {
        "start_layer", "goal_layer", "base_height", "max_ground_error"
    }:
        raise ValueError("Unexpected original PCT adapter settings.")
    if type(planner["use_quintic"]) is not bool:
        raise ValueError("use_quintic must be a boolean.")
    for value in (planner["max_heading_rate"], adapter["base_height"], adapter["max_ground_error"]):
        if type(value) not in (int, float) or not isfinite(value) or value <= 0:
            raise ValueError("Expected a positive finite heading rate, height and height tolerance.")
    for key in ("start_layer", "goal_layer"):
        if type(adapter[key]) is not int or adapter[key] < -1:
            raise ValueError(f"Invalid slice index for {key}.")
    return settings


def load_planner(root, map_path, config_path):
    """Load a trusted local tomogram into a fresh, process-isolated native planner.

    The original A* only resets a prior nonempty search result. Reinitializing
    per request prevents an unsuccessful search from affecting the next one.
    """
    planner = Path(root).resolve() / "planner"
    for folder in (planner, planner / "scripts"):
        if str(folder) not in sys.path:
            sys.path.insert(0, str(folder))
    from config import Config
    from planner_wrapper import TomogramPlanner

    if Path(sys.modules["planner_wrapper"].__file__).resolve().parent != planner / "scripts":
        raise RuntimeError("Run each PCT backend in a separate process.")
    settings = load_settings(config_path)
    config = Config()
    config.planner = deepcopy(config.planner)
    for key, value in settings["planner"].items():
        setattr(config.planner, key, value)
    backend = TomogramPlanner(config)
    # The upstream wrapper appends .pickle and retains neither cost nor ground.
    path = Path(map_path).resolve()
    backend.tomo_dir = str(path.parent) + "/"
    backend.loadTomogram(path.stem)
    with path.open("rb") as stream:
        data = pickle.load(stream)["data"]
    backend.trav = data[0].astype(np.float32)
    backend.elev_g = data[3].astype(np.float32)
    backend.astar_cost_threshold = 20.0  # Fixed in upstream initPlanner().
    return backend, settings["adapter"]


def select_layer(backend, point, index, requested, adapter):
    """Resolve a requested slice or the closest usable floor under a D1 base pose."""
    y, x = map(int, index)
    if not (0 <= x < backend.map_dim[0] and 0 <= y < backend.map_dim[1]):
        return None
    costs = backend.trav[:, x, y]
    heights = backend.elev_g[:, x, y]
    valid = np.isfinite(costs) & np.isfinite(heights) & (costs <= backend.astar_cost_threshold)
    if requested != -1:
        return requested if requested < len(valid) and valid[requested] else None
    error = np.abs(heights - (point[2] - adapter["base_height"]))
    choices = np.flatnonzero(valid & (error <= adapter["max_ground_error"]))
    if not len(choices):
        return None
    # Simplification can leave several slices representing the same surface.
    order = np.lexsort((choices, costs[choices], error[choices]))
    return int(choices[order[0]])


def plan_xyz(backend, adapter, request):
    """Set native slice indices, call the original planner and retain its complete XYZ output."""
    start, goal = np.asarray(request.start[:3]), np.asarray(request.goal[:3])
    indices = [backend.pos2idx(p[:2]).astype(int) for p in (start, goal)]
    first = select_layer(backend, start, indices[0], adapter["start_layer"], adapter)
    last = select_layer(backend, goal, indices[1], adapter["goal_layer"], adapter)
    if first is None or last is None:
        return None
    backend.start_idx[0], backend.end_idx[0] = first, last
    # The native optimizer assumes at least two search steps. Adjacent XY
    # cells on overlapping floors can still be a whole staircase apart.
    # Run the upstream search alone to check these cases before optimization.
    if np.max(np.abs(indices[0] - indices[1])) <= 1:
        backend.start_idx[1:], backend.end_idx[1:] = indices
        if not backend.planner.plan(backend.start_idx, backend.end_idx, False):
            return None
        if len(backend.planner.get_path_finder().get_result_matrix()) < 2:
            raise ValueError("Original PCT requires at least two search steps.")
    result = backend.plan(start[:2], goal[:2])
    if result is None:
        return None
    xyz = np.asarray(result, dtype=float)
    if xyz.ndim != 2 or xyz.shape[1] != 3 or len(xyz) < 2 or not np.isfinite(xyz).all():
        raise ValueError("Original PCT returned a malformed path.")
    return xyz


def base_poses(xyz):
    """Use path-tangent yaw for the D1 base, as in the TRON2 ROS adapter."""
    delta = np.diff(xyz[:, :2], axis=0)
    half_yaw = np.arctan2(delta[:, 1], delta[:, 0]) / 2
    angles = np.r_[half_yaw, half_yaw[-1]]
    return np.column_stack((xyz, np.zeros((len(xyz), 2)), np.sin(angles), np.cos(angles)))


def run_query(root, map_path, config_path, request):
    """Return map-frame base poses or an unreachable result to the ROS worker."""
    planner, adapter = load_planner(root, map_path, config_path)
    xyz = plan_xyz(planner, adapter, request)
    return None if xyz is None else base_poses(xyz).tolist()
