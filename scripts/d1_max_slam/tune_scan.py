"""Prepare paired SCAN trials for the stairwell benchmark."""

import math
import re

import yaml

from stairwell_planning import CONFIG

OVERRIDES = {
    "horizon": ("fsm.planning_horizon", "manager.planning_horizon"),
    "replan": ("fsm.thresh_replan",),
    "max_vel": ("manager.max_vel", "optimization.max_vel"),
    "max_acc": ("manager.max_acc", "optimization.max_acc"),
    "collision": ("optimization.lambda_collision",),
    "fitness": ("optimization.lambda_fitness",),
    "clearance": ("optimization.dist0",),
    "up": ("grid_map.obstacles_inflation_z_up",),
}


def trial_settings(path):
    """Read validated per-trial changes without depending on the installed defaults."""
    trials = yaml.safe_load(path.read_text())
    if not isinstance(trials, dict) or not trials:
        raise ValueError("Expected a nonempty mapping of SCAN trials.")
    for name, changes in trials.items():
        if not isinstance(name, str) or not re.fullmatch("[a-z][a-z0-9_]*", name):
            raise ValueError(f"Invalid SCAN trial name: {name}.")
        if not isinstance(changes, dict) or changes.keys() - OVERRIDES.keys() - {"algorithm", "spacing"}:
            raise ValueError(f"Invalid SCAN overrides in {name}: {changes}.")
        if changes.get("algorithm", "scan_planner") not in ("scan_planner", "scan_planner_tron2"):
            raise ValueError(f"Unknown SCAN algorithm in {name}.")
        if "spacing" in changes and changes.get("algorithm") == "scan_planner_tron2":
            raise ValueError("Only community SCAN accepts a reference spacing override.")
        for key, value in changes.items():
            if key == "algorithm":
                continue
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"Expected a positive finite {key} for {name}.")
    return trials


def load_trials(path):
    """Pair each executable selection with its complete, isolated native parameters."""
    expanded = {}
    for name, changes in trial_settings(path).items():
        algorithm = changes.get("algorithm", "scan_planner")
        settings = yaml.safe_load((CONFIG / "algorithms" / f"{algorithm}.yaml").read_text())
        expanded[name] = (algorithm, settings)
        if "spacing" in changes:
            settings["adapter"]["reference_spacing_m"] = float(changes["spacing"])
        params = settings["scan_planner_node"]["ros__parameters"]
        # The native node broadcasts a child frame even in a private ROS namespace.
        params["grid_map.sliding_map_frame_id"] = f"sliding_map_{name}"
        for key, value in changes.items():
            for target in OVERRIDES.get(key, ()):
                params[target] = float(value)
    return expanded
