"""Read benchmark definitions without importing a simulator or ROS."""

from hashlib import sha256
import json
import math
from pathlib import Path
import re

import numpy as np
import yaml

from ..configuration import SCENE_ROOT


PROMPTS = Path("src/visual_grasping/config/benchmarks/prompts")
# Resolve short pad contacts and limit tangential slip in multi-object benchmarks.
CONTACT_TIMESTEP_S = 0.001
BENCHMARK_CONTACT_OPTIONS = {"cone": "elliptic", "impratio": "10", "timestep": str(CONTACT_TIMESTEP_S)}


def identifier(value):
    """Reject paths and reserved XML punctuation in benchmark identifiers."""
    if not isinstance(value, str) or not re.fullmatch(r"[a-z][a-z0-9_]{0,47}", value):
        raise ValueError(f"Invalid benchmark identifier: {value!r}.")
    return value


def mesh_key(collection, key):
    """Share one CAD identifier between the editor and reviewed preset libraries."""
    prefix = "gso" if collection == "google_scanned_objects" else identifier(collection)
    return prefix + "_" + identifier(key)


def load_protocol(name):
    """Validate the manifest, layouts, evaluation settings and user prompts."""
    path = Path("src/visual_grasping/config/benchmarks") / (identifier(name) + ".yaml")
    spec = yaml.safe_load(path.read_text(encoding="utf-8"))
    spec["name"] = name
    identifier(spec["scene"])
    source = identifier(spec["collection"])
    if not 0.07 <= spec["lift_m"] <= 0.30:
        raise ValueError("Transport height is outside the scored lift interval.")
    manifest = Path("sim/objects") / source / "manifest.yaml"
    spec["assets"] = yaml.safe_load(manifest.read_text(encoding="utf-8"))
    if spec["scene"] == "robosuite_pick_place":
        config = SCENE_ROOT / spec["scene"] / "config.yaml"
        spec["arena"] = yaml.safe_load(config.read_text(encoding="utf-8"))
    if "base_setback_m" in spec:
        distance = spec["base_setback_m"]
        if (spec["scene"] != "nova5_tabletop" or type(distance) not in (float, int)
                or not math.isfinite(distance) or distance < 0):
            raise ValueError("A base setback requires a finite nonnegative distance on the Nova 5 tabletop.")
    if "observation_joints_rad" in spec:
        angles = np.asarray(spec["observation_joints_rad"], dtype=float)
        if angles.shape != (6,) or not np.isfinite(angles).all():
            raise ValueError(f"Expected six finite observation joint angles in {name}.")
    settings = spec["evaluation"]
    for key, lower in (("seed", 0), ("repetitions", 1)):
        if type(settings[key]) is not int or settings[key] < lower:
            raise ValueError(f"Invalid {key} in {name}.")
    for field in ("jitter_xy_m", "jitter_yaw_deg"):
        if not math.isfinite(settings[field]) or settings[field] < 0:
            raise ValueError(f"Invalid {field} in {name}.")
    if not spec["layouts"]:
        raise ValueError("At least one layout is required.")
    for layout, objects in spec["layouts"].items():
        identifier(layout)
        if not objects or not any("query" in item for item in objects.values()):
            raise ValueError(f"No targets in {layout}.")
        for key, item in objects.items():
            if identifier(key) not in spec["assets"]["objects"]:
                raise ValueError(f"Unknown asset {key} in {source}.")
            if np.shape(item["pose"]) != (3,) or not np.isfinite(item["pose"]).all():
                raise ValueError(f"Expected a finite [x, y, yaw] pose for {key}.")
            zone = item.get("zone")
            if zone is not None and (type(zone) is not int or zone < 0):
                raise ValueError(f"Invalid placement zone for {key}.")
            if "query" in item:
                query = item["query"]
                if not isinstance(query, dict) or not query or set(query) - {"text", "box_xyxy", "pixel_uv"}:
                    raise ValueError(f"Invalid prompt for {key}.")
                if "text" in query and (not isinstance(query["text"], str) or not query["text"].strip()):
                    raise ValueError(f"Expected a nonempty target description for {key}.")
    return spec


def apply_prompt_profile(spec, profile, *, fallback=False):
    """Set replacement or fallback text after checking the original fixtures.

    All other query fields and unspecified targets retain their original values.
    The effective queries must be in place before computing case IDs.
    """
    path = PROMPTS / (identifier(profile) + ".yaml")
    profiles = yaml.safe_load(path.read_text(encoding="utf-8"))
    phrases = profiles.get(spec["name"]) if isinstance(profiles, dict) else None
    if not isinstance(phrases, dict):
        raise ValueError(f"No prompt mapping for {spec['name']} in {path}.")
    targets = {key for layout in spec["layouts"].values() for key, item in layout.items()
               if "text" in item.get("query", {})}
    for key, text in phrases.items():
        if key not in targets or not isinstance(text, str) or not text.strip():
            raise ValueError(f"Invalid text override for {key} in {path}.")
    for layout in spec["layouts"].values():
        for key, item in layout.items():
            if key in phrases and "text" in item.get("query", {}):
                item["query"]["fallback_text" if fallback else "text"] = phrases[key].strip()


def session_prompt(query):
    """Keep text camera-independent and reproject only prompts with image coordinates."""
    if "pixel_uv" in query or "box_xyxy" in query:
        return {"gemini305": query.copy()}
    return query.copy()


def scene_path(spec, layout):
    """Keep generated files separate from stock XML and other benchmarks."""
    return SCENE_ROOT / spec["scene"] / "generated" / spec["name"] / (layout + ".xml")


def layout_fingerprint(spec, layout):
    """Invalidate layouts when geometry, contact settings or the initial arm pose change."""
    poses = {k: item["pose"] for k, item in spec["layouts"][layout].items()}
    payload = [spec["scene"], spec["collection"], spec["assets"]["revision"], poses, BENCHMARK_CONTACT_OPTIONS]
    if "arena" in spec:
        payload.extend([spec["arena"], spec["assets"]["arena_sha256"], spec["assets"]["arena_textures"]])
    if "observation_joints_rad" in spec:
        # Pose changes affect the scene ID without resampling the frozen objects.
        payload.append(spec["observation_joints_rad"])
    if spec.get("base_setback_m"):
        payload.append({"base_setback_m": spec["base_setback_m"]})
    return sha256(json.dumps(payload, sort_keys=True).encode()).hexdigest()


def base_frame_poses(spec, poses):
    """Map reference placements to the arm base without changing the stored fixtures.

    The base stays at the simulation origin, including on a separate stand.
    A setback shifts all tabletop objects along positive X, preserving Y and yaw.
    """
    setback = spec.get("base_setback_m", 0.0)
    return {name: [pose[0] + setback, *pose[1:]] for name, pose in poses.items()}


def marker_name(zone):
    """Return the designated deposit marker, including zone zero."""
    return "placement_marker" if zone is None else f"placement_marker_{zone}"


def bin_boxes(scene):
    """Yield each arena contact box as a name, base-frame center and half-size in meters.

    The imported BinsArena has translation-only fixed parents. Ignore its
    coincident visual boxes, decorative legs and room walls.
    """
    arena = scene.find("worldbody/body[@name='robosuite_arena']")
    if arena is None:
        return
    offset = np.fromstring(arena.get("pos"), sep=" ")
    for key in ("bin1", "bin2"):
        body = arena.find(f"body[@name='{key}']")
        origin = offset + np.fromstring(body.get("pos"), sep=" ")
        for index, geom in enumerate(body.findall("geom[@group='0'][@type='box']")):
            local = np.fromstring(geom.get("pos"), sep=" ")
            name = "floor" if np.all(local == 0) else f"wall_{index}"
            yield f"{key}_{name}", origin + local, np.fromstring(geom.get("size"), sep=" ")


def placement_xy(scene, zone=None):
    """Read the requested task goal without inspecting movable body states."""
    name = marker_name(zone)
    geom = scene.find(f"worldbody/geom[@name='{name}']")
    if geom is None:
        raise ValueError(f"Missing placement marker: {name}.")
    return np.fromstring(geom.get("pos"), sep=" ")[:2]


def poses_for(spec, layout, repeat):
    """Use fixed poses first, then deterministic jitter shared by all routes and targets."""
    settings = spec["evaluation"]
    index = list(spec["layouts"]).index(layout)
    rng = np.random.default_rng([settings["seed"], index, repeat])
    spread = np.array([settings["jitter_xy_m"]] * 2 + [settings["jitter_yaw_deg"]])
    return {name: (np.asarray(item["pose"]) + (rng.uniform(-spread, spread) if repeat else 0)).tolist()
            for name, item in spec["layouts"][layout].items()}
