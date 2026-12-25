"""Translate D1 Max requests into calls to the pinned TRON2 TomogramPlanner."""

from copy import deepcopy
from functools import lru_cache
from math import isfinite
from pathlib import Path
import sys

import numpy as np
import yaml


def load_settings(path):
    """Reject misspelled or ill-typed parameters before loading the native backend."""
    settings = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    fields = {
        "planner": {"use_quintic", "max_heading_rate", "gateway_traversability_threshold",
                    "gateway_elevation_threshold"},
        "wrapper": {"astar_cost_threshold", "safe_cost_margin", "step_cost_weight", "path_height_offset"},
        "navigation": {"start_layer", "goal_layer", "keep_goal_on_start_layer", "align_path_z_to_pose",
                       "max_path_z_alignment"},
    }
    if not isinstance(settings, dict) or settings.keys() != fields.keys():
        raise ValueError("PCT requires planner, wrapper and navigation settings.")
    for section, names in fields.items():
        values = settings[section]
        if not isinstance(values, dict) or values.keys() != names:
            raise ValueError(f"Expected PCT {section} parameters: {sorted(names)}")
        for key, value in values.items():
            if key in ("use_quintic", "keep_goal_on_start_layer", "align_path_z_to_pose"):
                valid = isinstance(value, bool)
            elif key in ("start_layer", "goal_layer"):
                valid = type(value) is int and value >= -1
            else:
                valid = type(value) in (int, float) and isfinite(value) and value >= 0
            if not valid:
                raise ValueError(f"Invalid PCT parameter {section}.{key}: {value!r}")
    return settings


@lru_cache(maxsize=1)
def load_planner(root, map_path, config_path):
    """Initialize upstream PCT in a dedicated process using a trusted local pickle."""
    # Upstream imports 'lib', 'config' and 'utils' as top-level modules.
    # These search paths must never leak into the ROS adapter or other algorithms.
    planner = Path(root) / "planner"
    sys.path[:0] = [str(planner / "scripts"), str(planner)]
    from config import Config
    from planner_wrapper import TomogramPlanner

    settings = load_settings(config_path)
    config = Config()
    for section in ("planner", "wrapper"):
        group = deepcopy(getattr(config, section))
        for name, value in settings[section].items():
            setattr(group, name, value)
        setattr(config, section, group)
    backend = TomogramPlanner(config)
    backend.loadTomogram(str(map_path))
    return backend, settings["navigation"]


def plan_xyz(backend, navigation, request):
    """Run upstream search and apply the same Z and start convention as navigation_plan.py.

    Returns:
        The ordered map-frame XYZ array, or None for an unreachable goal.
    """
    start = np.asarray(request.start[:3], dtype=np.float64)
    goal = np.asarray(request.goal[:3], dtype=np.float64)
    start_layer = None if navigation["start_layer"] == -1 else navigation["start_layer"]
    end_layer = None if navigation["goal_layer"] == -1 else navigation["goal_layer"]
    keep = navigation["keep_goal_on_start_layer"]
    try:
        start_idx, end_idx = backend.pos2idx(start), backend.pos2idx(goal)
        first = backend.selectLayer(start, start_idx, start_layer)
        if keep and end_layer is None:
            try:
                last = backend.selectLayer(goal, end_idx, first)
            except ValueError:
                last = backend.selectLayer(goal, end_idx, None)
        else:
            last = backend.selectLayer(goal, end_idx, end_layer)
    except ValueError:
        return None
    # A* omits the start. The native optimizer dereferences front()/back()
    # and requires at least two path points. A single step can also change
    # slices, but cannot change slices without moving in XY.
    distance = np.max(np.abs(start_idx - end_idx))
    if (distance == 0 and first == last) or (distance == 1 and abs(first - last) <= 1):
        raise ValueError("PCT requires at least two search steps before optimization.")
    path = backend.plan(start, goal, start_layer=start_layer, end_layer=end_layer,
                        keep_goal_on_start_layer=keep)
    if path is None or len(path) == 0:
        return None
    points = np.array(path, dtype=np.float64, copy=True)
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError("PCT returned a malformed trajectory.")
    if navigation["align_path_z_to_pose"]:
        shift = float(start[2] - points[0, 2])
        if abs(shift) > navigation["max_path_z_alignment"]:
            raise ValueError(f"PCT path requires excessive Z alignment ({shift:.3f} m).")
        points[:, 2] += shift
    points[0] = start
    return points


def run_query(root, map_path, config_path, request):
    """Reuse the loaded map in a single worker and convert yaw with upstream traj2ros."""
    from builtin_interfaces.msg import Time
    from d1_max_slam.global_planning_ros import pose_values

    backend, navigation = load_planner(root, map_path, config_path)
    trajectory = plan_xyz(backend, navigation, request)
    if trajectory is None:
        return None
    from utils import traj2ros

    message = traj2ros(trajectory, stamp=Time())
    return [pose_values(pose) for pose in message.poses]
