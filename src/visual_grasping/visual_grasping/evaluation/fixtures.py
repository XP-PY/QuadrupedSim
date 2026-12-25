"""Freeze and validate route-independent targeted trials for paired evaluation."""

import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from ..configuration import STRATEGIES, canonical_strategy
from .metrics import digest
from .motion import BASE_CONDITIONS, validate_settings
from .pick_place import configure, reset_poses
from .protocol import base_frame_poses, identifier, layout_fingerprint, load_protocol, scene_path


SUITES = Path("src/visual_grasping/config/benchmarks/suites")


def load_suite(name):
    """Read a named matrix and reject duplicate or unsupported experiments."""
    spec = yaml.safe_load((SUITES / f"{identifier(name)}.yaml").read_text(encoding="utf-8"))
    for key, options in (("routes", ("preset", "point2pose")), ("strategies", STRATEGIES)):
        values = spec[key]
        if key == "strategies" and isinstance(values, list):
            values = spec[key] = [canonical_strategy(value) for value in values]
        if not isinstance(values, list) or not values or len(set(values)) != len(values) or set(values) - set(options):
            raise ValueError(f"Expected distinct supported values for {key}.")
    if "motion_conditions" in spec or "base_disturbance" in spec:
        conditions = spec.get("motion_conditions")
        if (not isinstance(conditions, list) or not conditions or len(set(conditions)) != len(conditions)
                or set(conditions) - set(BASE_CONDITIONS)):
            raise ValueError("Expected distinct static or base motion conditions.")
        validate_settings(spec.get("base_disturbance"))
    if spec["camera_model"] not in ("gemini305", "ideal"):
        raise ValueError("Select a specific sensor for paired tests.")
    if spec.get("cad", "stl") not in ("stl", "texture"):
        raise ValueError("Select stl or texture for preset registration.")
    if type(spec["seed"]) is not int or spec["seed"] < 0:
        raise ValueError("Expected a nonnegative seed.")
    if not spec["benchmarks"] or any(type(n) is not int or n < 1 for n in spec["benchmarks"].values()):
        raise ValueError("Each benchmark requires a positive number of layouts per target.")
    if Path(spec["fixtures"]).name != spec["fixtures"] or not spec["fixtures"].endswith(".json"):
        raise ValueError("Use a JSON filename in the suite directory.")
    return spec


def signature(spec):
    """Bind layouts, prompts, asset revisions, symmetry and goal definitions."""
    return digest([spec["name"], spec["assets"], spec["layouts"], spec["lift_m"], spec.get("arena")])


def freeze_cases(suite):
    """Draw and serialize all poses once, without consulting any algorithm outputs."""
    sets = {}
    for name, repetitions in suite["benchmarks"].items():
        spec = load_protocol(name)
        configure(spec, "targeted", "random", suite["seed"])
        layouts = {}
        for layout in spec["layouts"]:
            scene = ET.parse(scene_path(spec, layout)).getroot()
            if scene.get("model") != layout_fingerprint(spec, layout):
                raise ValueError(f"Rebuild stale layout {layout}.")
            # Store the reference placements once, independently of the arm mount.
            reference = dict(spec, base_setback_m=0.0)
            layouts[layout] = [reset_poses(reference, layout, repeat, scene) for repeat in range(repetitions)]
        sets[name] = {"signature": signature(spec), "layouts": layouts}
    return {"version": 1, "seed": suite["seed"], "benchmarks": sets}


def read_cases(path, spec, repetitions):
    """Validate reference placements and return them in the current arm base frame."""
    saved = json.loads(Path(path).read_text(encoding="utf-8"))
    settings = spec["evaluation"]
    if (saved["version"] != 1 or saved["seed"] != settings["seed"]
            or settings["mode"] != "targeted" or settings["sampling"] != "random"):
        raise ValueError("Frozen cases require the matching random seed and targeted mode.")
    entry = saved["benchmarks"][spec["name"]]
    layouts = entry["layouts"]
    if entry["signature"] != signature(spec) or layouts.keys() != spec["layouts"].keys():
        raise ValueError("Fixture inputs changed. Create a new version of the test set.")
    for layout, rows in layouts.items():
        if len(rows) != repetitions:
            raise ValueError(f"Repetition count does not match frozen layout {layout}.")
        for row in rows:
            if row.keys() != spec["layouts"][layout].keys():
                raise ValueError(f"Object set changed for {layout}.")
            for pose in row.values():
                if np.shape(pose) != (3,) or not np.isfinite(pose).all():
                    raise ValueError(f"Invalid frozen pose in {layout}.")
    return {key: [base_frame_poses(spec, row) for row in rows] for key, rows in layouts.items()}


def case_id(benchmark, layout, repeat, mode, step, scene_sha, camera, case):
    """Match paired attempts by requested state, never by success or output order."""
    return digest([benchmark, layout, repeat, mode, step, scene_sha, camera, case])
