"""Load tabletop settings from named YAML sections."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


SCENE_ROOT = Path("sim/scenes/visual_grasping")
TABLETOP_DIR = SCENE_ROOT / "nova5_tabletop"

STRATEGIES = ("open_loop", "staged_closed_loop", "visual_servoing")
TRACKERS = ("none", "foundationpose", "point2pose")
CAMERA_MODELS = ("auto", "ideal", "gemini305")


def resolve_camera_model(scene, requested):
    """Choose sensor effects without changing the optical geometry of a scene."""
    if requested not in CAMERA_MODELS:
        raise ValueError(f"Unsupported camera_model: {requested}.")
    if requested == "auto":
        return "gemini305" if scene.find(".//geom[@name='ctek_gemini305']") is not None else "ideal"
    return requested


# Keep the settings passed to pipeline components compatible with flat YAML files.
_CONFIG_FIELDS = {
    "scene": {
        "planning_frame": "planning_frame",
        "support_z_m": "support_z_m",
    },
    "depth_cluster": {
        "workspace_m": "workspace_m",
        "voxel_m": "cluster_voxel_m",
        "minimum_target_points": "minimum_target_points",
    },
    "sam3": {
        "port": "sam3_port",
        "confidence_threshold": "sam3_confidence_threshold",
    },
    "scene_obstacles": {
        "workspace_m": "obstacle_workspace_m",
        "cell_m": "obstacle_cell_m",
        "minimum_points": "obstacle_minimum_points",
        "padding_m": "obstacle_padding_m",
    },
    "graspgenx": {
        "port": "graspgenx_port",
        "samples": "graspgenx_samples",
        "max_candidates": "max_candidates",
    },
    "anygrasp": {
        "port": "anygrasp_port",
        "max_candidates": "anygrasp_max_candidates",
        "max_points": "anygrasp_max_points",
    },
    "candidate_checks": {
        "overhead_preference_weight": "overhead_preference_weight",
        "approach_m": "approach_m",
        "finger_support_clearance_m": "finger_support_clearance_m",
        "maximum_insertion_adjustment_m": "maximum_insertion_adjustment_m",
        "maximum_centering_adjustment_m": "maximum_centering_adjustment_m",
    },
    "moveit": {"velocity_scale": "velocity_scale"},
    "pick_place": {
        "lift_m": "lift_m",
        "placement_clearance_m": "placement_clearance_m",
    },
}


def load_config(path: Path) -> dict:
    """Read a grasping configuration and resolve its component settings.

    Args:
        path: A UTF-8 YAML configuration file.

    Returns:
        The configuration with each section's settings available under the keys
        used by the pipeline. Nested settings take precedence over flat keys.

    Raises:
        OSError: The configuration file could not be read.
        ValueError: The YAML or one of its configuration mappings is invalid.
    """
    try:
        config = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as error:
        raise ValueError(f"Invalid YAML in {path}: {error}") from error
    if not isinstance(config, dict):
        raise ValueError(f"The grasping configuration in {path} must be a mapping.")

    for section_name, fields in _CONFIG_FIELDS.items():
        section = config.get(section_name, {})
        if not isinstance(section, dict):
            raise ValueError(f"The configuration section '{section_name}' must be a mapping.")
        config.update({key: section[field] for field, key in fields.items() if field in section})
    if config.get("moveit", {}).get("path_mode", "legacy") not in ("legacy", "hybrid"):
        raise ValueError("moveit.path_mode must be legacy or hybrid.")
    obstacle_keys = set(_CONFIG_FIELDS["scene_obstacles"].values())
    if obstacle_keys.intersection(config) and not obstacle_keys.issubset(config):
        missing = sorted(obstacle_keys.difference(config))
        raise ValueError(f"Incomplete scene_obstacles configuration. Missing {missing}.")
    preset = config.setdefault("preset", {})
    if not isinstance(preset, dict) or not isinstance(preset.get("symmetry", {}), dict):
        raise ValueError("The preset and preset.symmetry sections must be mappings.")
    preset.setdefault("directory", "results/grasp_editor/libraries")
    tolerance = preset.setdefault("surface_tolerance_m", 0.004)
    if type(tolerance) not in (int, float) or not math.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("preset.surface_tolerance_m must be a positive finite distance in meters.")
    switches = preset.setdefault("max_reselections", 0)
    if type(switches) is not int or switches < 0:
        raise ValueError("preset.max_reselections must be a nonnegative integer.")
    for mesh, symmetry in preset.get("symmetry", {}).items():
        if symmetry not in ("cube", "axial"):
            raise ValueError(f"Unsupported preset symmetry for {mesh}: {symmetry}.")
    refinement = config.setdefault("preset_refinement", {})
    if not isinstance(refinement, dict) or type(refinement.get("enabled", False)) is not bool:
        raise ValueError("Expected a preset_refinement mapping with a boolean enabled flag.")
    if refinement.get("enabled"):
        limit = refinement.get("max_attempts", 96)
        if type(limit) is not int or not 1 <= limit <= 500:
            raise ValueError("preset_refinement.max_attempts must be between 1 and 500.")
        refinement["max_attempts"] = limit
        for key in ("insertion_m", "lateral_m", "yaw_deg", "approach_delta_m", "narrow_by_m"):
            refinement.setdefault(key, 0.0)
    config.setdefault("target_tracker", "none")
    if config["target_tracker"] not in TRACKERS:
        raise ValueError(f"Unsupported target_tracker: {config['target_tracker']}.")
    config["tracking_config"] = path.parent / config.get("tracking_config", "wrist_tracking.yaml")
    return config


def select_strategy(config, strategy=None):
    """Resolve explicit or legacy controller selection after tracker overrides."""
    name = strategy or config.get("control_strategy", "auto")
    if name == "auto":
        name = "open_loop" if config["target_tracker"] == "none" else "staged_closed_loop"
    if name not in STRATEGIES:
        raise ValueError(f"Unknown control strategy: {name}.")
    if name != "open_loop":
        if config["target_tracker"] == "none":
            raise ValueError(f"{name} requires a target tracker.")
        defaults = {
            "staged_closed_loop": {"interrupt_translation_m": 0.012, "interrupt_rotation_deg": 10.0},
            "visual_servoing": {
                "control_frequency_hz": 40.0, "linear_gain": 8.0, "angular_gain": 8.0,
                "max_speed_m_s": 0.15, "max_angular_speed_rad_s": 1.5,
                "timeout_s": 22.0, "handoff_m": 0.045,
            },
        }[name]
        params = config.setdefault(name, {})
        if not isinstance(params, dict):
            raise ValueError(f"Expected a mapping for {name}.")
        if name == "staged_closed_loop" and "approach_scale" in params:
            scale = params["approach_scale"]
            if type(scale) not in (float, int) or not 0 < scale <= 1:
                raise ValueError("staged_closed_loop.approach_scale must be in (0, 1].")
        for key, default in defaults.items():
            value = params.setdefault(key, default)
            if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name}.{key} must be finite and positive.")
        if name == "visual_servoing":
            if not 20 <= params["control_frequency_hz"] <= 100:
                raise ValueError("Servo frequency must be between 20 and 100 Hz.")
            if config["planning_frame"] != "dummy_link":
                raise ValueError("Servo requires the configured Nova 5 planning frame dummy_link.")
    config["control_strategy"] = name
    return name


def session_settings(path: Path) -> dict:
    """Read a session or a one-level shortcut with defaults in the same directory."""
    settings = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(settings, dict):
        raise ValueError("The interactive configuration must be a mapping.")
    if "defaults" in settings:
        defaults = path.with_name(settings.pop("defaults"))
        base = yaml.safe_load(defaults.read_text(encoding="utf-8"))
        if not isinstance(base, dict) or "defaults" in base:
            raise ValueError("Session defaults must be a standalone YAML mapping.")
        settings = {**base, **settings}
    return settings


def camera_prompt(row, scene):
    """Select the prompt matching the scene's optical geometry, independent of noise."""
    if not isinstance(row, dict) or "gemini305" not in row:
        return row
    selected = row.copy()
    alternate = selected.pop("gemini305")
    if scene is not None and resolve_camera_model(scene, "auto") == "gemini305":
        if not isinstance(alternate, dict) or set(alternate) - {"pixel_uv", "box_xyxy", "text", "fallback_text"}:
            raise ValueError("Expected a Gemini 305 text, pixel_uv or box_xyxy prompt.")
        for field in ("pixel_uv", "box_xyxy", "text", "fallback_text"):
            selected.pop(field, None)
        selected.update(alternate)
        camera = scene.find(".//camera[@name='wrist_camera']")
        if camera is not None:
            # Built-in Gemini prompts refer to 640 x 400 RGB at 68 degrees.
            # Reproject their rays when using another resolution or field of view.
            w, h = map(int, camera.get("resolution").split())
            half_angle = math.radians(float(camera.get("fovy"))) / 2
            scale = h / 400 * math.tan(math.radians(34)) / math.tan(half_angle)
            for field, count in (("pixel_uv", 2), ("box_xyxy", 4)):
                if field not in selected:
                    continue
                values = selected[field]
                if (not isinstance(values, list) or len(values) != count
                        or not all(type(x) is int and x >= 0 for x in values)):
                    raise ValueError(f"Expected {count} nonnegative integers for Gemini 305 {field}.")
                selected[field] = [
                    round((v - (320, 200)[i % 2]) * scale + (w, h)[i % 2] / 2)
                    for i, v in enumerate(values)
                ]
    return selected


def load_interactive(path: Path, *, route=None, scene=None, strategy=None) -> dict:
    """Resolve a session file and validate its choices before starting processes.

    Args:
        path: Interactive YAML path. The pipeline path is relative to this file.
            Scene IDs are relative to SCENE_ROOT. Results are relative to the repository root.
        route: Optional named tracker and generator pair.
        scene: Optional scene key shared with the wrist tracking experiments.
        strategy: Optional control strategy, independent of the perception route.

    Returns:
        Session settings with an absolute scene path and resolved pipeline.

    Raises:
        ValueError: The session or a selected combination is unsupported.
    """
    from visual_grasping.perception.grasp_generation import GRASP_GENERATORS

    settings = session_settings(path)
    settings["pipeline_config"] = path.parent / settings["pipeline_config"]
    pipeline = load_config(settings["pipeline_config"])
    variant = settings["scene"]
    if "routes" in settings:
        route = route or settings["route"]
        scene = scene or variant
        if not isinstance(settings["routes"], dict) or not isinstance(settings.get("scenes"), dict):
            raise ValueError("Named sessions require routes and scenes mappings.")
        if route not in settings["routes"] or scene not in settings["scenes"]:
            raise ValueError(f"Unknown route or scene: {route}, {scene}.")
        pair = settings["routes"][route]
        if not isinstance(pair, dict) or set(pair) != {"target_tracker", "grasp_generator"}:
            raise ValueError(f"Route {route} must specify a tracker and a grasp generator.")
        settings.update(pair, route=route)
        tracking = pipeline["tracking_config"]
        layouts = yaml.safe_load(tracking.read_text(encoding="utf-8"))["scenes"]
        if scene not in layouts:
            raise ValueError(f"Scene {scene} is missing from {tracking}.")
        layout = layouts[scene]
        variant = "nova5_tabletop/" + Path(layout["xml"]).stem
        settings["cases"] = tracking.parent / layout["cases"]
        settings["targets"] = settings["scenes"][scene]
    elif route or scene:
        raise ValueError("Named overrides require a session with routes and scenes.")
    parts = Path(variant).parts
    benchmark = (len(parts) == 4 and parts[1] == "generated"
                 and all(p.isidentifier() for p in parts))
    multiple = benchmark or variant in ("nova5_tabletop/multi_object", "nova5_tabletop/tracking_ycb")
    if not multiple and variant not in ("nova5_tabletop/scene", "nova5_tabletop/bottle"):
        raise ValueError(f"Unsupported interactive scene: {variant}.")
    settings["scene"] = (SCENE_ROOT / (variant + ".xml")).resolve()
    if benchmark and not settings["scene"].is_file():
        raise FileNotFoundError("Build the layouts with python -m scripts.visual_grasping.build_benchmark.")
    for key, choices in (
        ("target_selector", ("sam3", "depth_cluster")),
        ("grasp_generator", GRASP_GENERATORS),
        ("target_tracker", TRACKERS),
        ("planner", ("moveit",)),
        ("executor", ("ros_actions",)),
    ):
        pipeline[key] = settings.get(key, pipeline.get(key))
        if pipeline[key] not in choices:
            raise ValueError(f"Unsupported {key}: {pipeline[key]}.")
    if pipeline["grasp_generator"] == "preset" and pipeline["target_tracker"] != "foundationpose":
        raise ValueError("Preset grasps require FoundationPose registration.")
    settings["control_strategy"] = select_strategy(pipeline, strategy or settings.get("control_strategy"))
    settings["pipeline"] = pipeline

    if pipeline["target_selector"] == "depth_cluster":
        if multiple:
            raise ValueError("Depth clustering requires a single-object scene.")
        settings["targets"] = [{"name": "foreground"}]
    else:
        targets = settings.get("targets")
        if not isinstance(targets, list) or not targets:
            raise ValueError("SAM 3 requires at least one target.")
        if settings["scene"].is_file():
            root = ET.parse(settings["scene"]).getroot()
            settings["targets"] = targets = [camera_prompt(t, root) for t in targets]
        for target in targets:
            if not isinstance(target, dict) or not isinstance(target.get("name"), str):
                raise ValueError("Each target requires a name.")
            if pipeline["target_tracker"] != "foundationpose":
                target.pop("mesh", None)
            if multiple and pipeline["target_tracker"] == "foundationpose" and not target.get("mesh"):
                raise ValueError("Each FoundationPose target in a multi-object scene needs a mesh key.")
            if not any(target.get(key) for key in ("text", "pixel_uv", "box_xyxy")):
                raise ValueError("Each SAM 3 target requires text, pixel_uv, or box_xyxy.")
            if "text" in target and not isinstance(target["text"], str):
                raise ValueError("Target text must be a string.")
            for field, count in (("pixel_uv", 2), ("box_xyxy", 4)):
                if field in target:
                    values = target[field]
                    if (not isinstance(values, list) or len(values) != count
                            or not all(type(x) is int and x >= 0 for x in values)):
                        raise ValueError(f"Expected {count} nonnegative integers for {field}.")

    visual = settings.setdefault("visualization", {})
    for flag in ("mujoco", "rviz", "tile_windows", "rgb", "depth", "segmentation", "pointcloud",
                 "grasp_candidates", "collision_boxes"):
        if not isinstance(visual.setdefault(flag, True), bool):
            raise ValueError(f"visualization.{flag} must be a boolean.")
    experiment = settings.setdefault("experiment", {})
    if not isinstance(experiment.setdefault("save_results", True), bool):
        raise ValueError("experiment.save_results must be a boolean.")
    experiment.setdefault("output_dir", "results/visual_grasping/interactive")
    return settings
