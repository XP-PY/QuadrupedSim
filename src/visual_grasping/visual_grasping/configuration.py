"""Load tabletop settings from named YAML sections."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


SCENE_ROOT = Path("sim/scenes/visual_grasping")
TABLETOP_DIR = SCENE_ROOT / "nova5_tabletop"

SERVO_STRATEGIES = ("hybrid_servoing", "full_servoing", "visual_servoing")
MPC_STRATEGIES = ("ik_interp_mpc", "mpc", "curobo_mpc")
DIRECT_STRATEGIES = ("ik_interp", "curobo")
STRATEGIES = ("open_loop", "staged_closed_loop", *SERVO_STRATEGIES, *MPC_STRATEGIES, *DIRECT_STRATEGIES)
CAD_TRACKERS = ("foundationpose", "m3t", "point2pose_model")
TRACKERS = ("none", *CAD_TRACKERS, "point2pose")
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
        "lift_clearance_m": "lift_clearance_m",
        "lift_retraction_m": "lift_retraction_m",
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
    ranking = preset.setdefault("ranking", {})
    if not isinstance(ranking, dict):
        raise ValueError("preset.ranking must be a mapping.")
    for key, lo, hi in (("candidates", 1, 10), ("extra_attempts", 0, 30)):
        value = ranking.setdefault(key, 1 if key == "candidates" else 6)
        if type(value) is not int or not lo <= value <= hi:
            raise ValueError(f"preset.ranking.{key} must be an integer in [{lo}, {hi}].")
    margin = ranking.setdefault("clearance_m", .015)
    if type(margin) not in (int, float) or not math.isfinite(margin) or margin <= 0:
        raise ValueError("preset.ranking.clearance_m must be a positive finite distance.")
    for mesh, symmetry in preset.get("symmetry", {}).items():
        if symmetry not in (None, "cube", "axial"):
            raise ValueError(f"Unsupported preset symmetry for {mesh}: {symmetry}.")
    refinement = config.setdefault("preset_refinement", {})
    if not isinstance(refinement, dict) or type(refinement.get("enabled", False)) is not bool:
        raise ValueError("Expected a preset_refinement mapping with a boolean enabled flag.")
    # Archived configurations may still contain the old per-search cap.
    refinement.pop("max_attempts", None)
    if refinement.get("enabled"):
        for key in ("insertion_m", "lateral_m", "yaw_deg", "approach_delta_m"):
            refinement.setdefault(key, 0.0)
    distance = config.get("lift_retraction_m", 0.)
    if type(distance) not in (float, int) or not math.isfinite(distance) or distance < 0.:
        raise ValueError("pick_place.lift_retraction_m must be finite and nonnegative.")
    if distance:
        height = config.get("lift_m")
        clearance = config.get("lift_clearance_m")
        if (not all(type(x) in (float, int) and math.isfinite(x) for x in (height, clearance))
                or not 0. < clearance < height):
            raise ValueError("Expected 0 < pick_place.lift_clearance_m < pick_place.lift_m.")
    config.setdefault("target_tracker", "none")
    if config["target_tracker"] not in TRACKERS:
        raise ValueError(f"Unsupported target_tracker: {config['target_tracker']}.")
    config["tracking_config"] = path.parent / config.get("tracking_config", "wrist_tracking.yaml")
    return config


def servo_to_grasp(config):
    """Return whether the controller must finish at the grasp without an action descent."""
    mode = config["control_strategy"]
    return mode == "full_servoing" or (
        mode == "hybrid_servoing" and config.get(mode, {}).get("handoff_m") == 0
    )


def force_closure(config):
    """Enable finger sensing only for the opted-in IK interpolation controller."""
    return (config["control_strategy"] == "ik_interp_mpc"
            and config["ik_interp_mpc"].get("closure", "incremental") in ("single", "follow"))


def approach_reaches_grasp(config):
    """Return whether the approach controller also executes the final insertion."""
    return config["control_strategy"] in (*MPC_STRATEGIES, *DIRECT_STRATEGIES) or servo_to_grasp(config)


def canonical_strategy(name):
    """Map the original interpolation controller name to its public strategy ID."""
    return "ik_interp_mpc" if name == "legacy_mpc" else name


def validate_approach_ranking(options):
    """Validate soft approach preferences without weakening the 2 mm safety gate."""
    if not isinstance(options, dict) or type(options.get("enabled", False)) is not bool:
        raise ValueError("ik_interp_mpc.approach_ranking must be a mapping with a boolean enabled flag.")
    view = options.setdefault("min_visible_fraction", .5)
    if type(view) not in (float, int) or not 0 < view <= 1:
        raise ValueError("approach_ranking.min_visible_fraction must be in (0, 1].")
    clearance = options.setdefault("preferred_clearance_m", .006)
    if type(clearance) not in (float, int) or not math.isfinite(clearance) or clearance < .002:
        raise ValueError("approach_ranking.preferred_clearance_m must be finite and at least 0.002 m.")
    wrist = options.get("wrist_travel_weight", 0.)
    if type(wrist) not in (float, int) or not 0 <= wrist < 1:
        raise ValueError("approach_ranking.wrist_travel_weight must be in [0, 1).")


def validate_endpoint_ranking(options):
    """Check optional IK-MPC endpoint probes without enabling them for older files."""
    if not isinstance(options, dict) or type(options.get("enabled", False)) is not bool:
        raise ValueError("ik_interp_mpc.endpoint_ranking must be a mapping with a boolean enabled flag.")
    for key, default in (("translation_m", .003), ("rotation_deg", 3.)):
        value = options.setdefault(key, default)
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"endpoint_ranking.{key} must be finite and positive.")
    if options["rotation_deg"] >= 180:
        raise ValueError("endpoint_ranking.rotation_deg must be below 180 degrees.")
    extra = options.setdefault("extra_attempts", 0)
    if type(extra) is not int or extra < 0:
        raise ValueError("endpoint_ranking.extra_attempts must be a nonnegative integer.")


def select_strategy(config, strategy=None):
    """Resolve explicit or legacy controller selection after tracker overrides."""
    name = canonical_strategy(strategy or config.get("control_strategy", "auto"))
    if name == "ik_interp_mpc" and "legacy_mpc" in config:
        if name in config:
            raise ValueError("Define only one parameter block for ik_interp_mpc and legacy_mpc.")
        config[name] = config.pop("legacy_mpc")
    if name == "auto":
        name = "open_loop" if config["target_tracker"] == "none" else "staged_closed_loop"
    if name not in STRATEGIES:
        raise ValueError(f"Unknown control strategy: {name}.")
    if name != "open_loop":
        if config["target_tracker"] == "none":
            raise ValueError(f"{name} requires a target tracker.")
        if name in SERVO_STRATEGIES:
            defaults = {
                "control_frequency_hz": 40.0, "linear_gain": 8.0, "angular_gain": 8.0,
                "max_speed_m_s": 0.15, "max_angular_speed_rad_s": 1.5,
                "timeout_s": 22.0, "stall_scale": .05, "stall_window_s": 1.,
                "stall_translation_m": .001, "stall_rotation_deg": .5,
            }
            if name != "full_servoing":
                defaults["handoff_m"] = 0.045
        elif name in DIRECT_STRATEGIES:
            defaults = dict(approach_scale=.15, timeout_s=32., max_correction_rad=.35,
                            max_velocity_rad_s=.6, max_acceleration_rad_s2=1.6,
                            update_translation_m=.005, update_rotation_deg=3.)
        elif name in MPC_STRATEGIES:
            defaults = {
                "step_s": .05, "horizon": 12, "smoothness": .000125,
                "max_velocity_rad_s": .6, "max_acceleration_rad_s2": 1.6,
                "approach_scale": .15, "timeout_s": 32.,
            }
            if name == "ik_interp_mpc":
                defaults.update(max_correction_rad=.35, progress_lag_rad=.06,
                                terminal_distance_m=.025, placement_radius_m=.015,
                                contact_force_n=2., contact_hold_s=.06, contact_limit_n=45.,
                                position_std_m=.002, rotation_std_rad=.025,
                                acceleration_std_m_s2=.04, angular_acceleration_std_rad_s2=.12)
            else:
                defaults.update(position_response=.19, path_weight=1., progress_weight=.012,
                                rate_weight=.001, position_weight=.25, orientation_weight=.006,
                                max_path_error_rad=.3)
            if name == "curobo_mpc":
                defaults.update(update_translation_m=.005, update_rotation_deg=3.)
        else:
            defaults = {"interrupt_translation_m": 0.012, "interrupt_rotation_deg": 10.0}
        params = config.setdefault(name, {})
        if not isinstance(params, dict):
            raise ValueError(f"Expected a mapping for {name}.")
        if name == "ik_interp_mpc" and params.get("prediction", "none") not in ("none", "kalman"):
            raise ValueError("ik_interp_mpc.prediction must be none or kalman.")
        if name == "ik_interp_mpc" and params.get("closure", "incremental") not in (
                "incremental", "single", "follow"):
            raise ValueError("ik_interp_mpc.closure must be incremental, single or follow.")
        if name == "full_servoing" and "handoff_m" in params:
            raise ValueError("Full servoing ends at the grasp pose and cannot specify handoff_m.")
        if name in ("full_servoing", "hybrid_servoing"):
            allowed = ("direct", "guided") if name == "full_servoing" else ("direct", "planned")
            if params.setdefault("travel_mode", "direct") not in allowed:
                raise ValueError(f"{name}.travel_mode must be one of {allowed}.")
            if params["travel_mode"] == "guided":
                defaults.update(lookahead_m=0.04, lookahead_rad=0.25)
        if name in ("staged_closed_loop", "hybrid_servoing", *MPC_STRATEGIES, *DIRECT_STRATEGIES) and "approach_scale" in params:
            scale = params["approach_scale"]
            if type(scale) not in (float, int) or not 0 < scale <= 1:
                raise ValueError(f"{name}.approach_scale must be in (0, 1].")
        for key, default in defaults.items():
            value = params.setdefault(key, default)
            if (name == "hybrid_servoing" and key == "handoff_m"
                    and type(value) in (float, int) and value == 0):
                continue
            if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name}.{key} must be finite and positive.")
        if name in MPC_STRATEGIES:
            if name == "ik_interp_mpc":
                validate_approach_ranking(params.get("approach_ranking", {}))
                validate_endpoint_ranking(params.get("endpoint_ranking", {}))
                if "adaptive_timeout" in params:
                    timing = params["adaptive_timeout"]
                    if not isinstance(timing, dict):
                        raise ValueError("ik_interp_mpc.adaptive_timeout must be a mapping.")
                    for key in ("duration_scale", "maximum_s", "stall_s"):
                        value = timing.get(key)
                        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                            raise ValueError(f"adaptive_timeout.{key} must be finite and positive.")
                    if timing["maximum_s"] < params["timeout_s"]:
                        raise ValueError("adaptive_timeout.maximum_s must cover timeout_s.")
                if params.get("command_space", "joint") not in ("servop", "joint"):
                    raise ValueError("ik_interp_mpc.command_space must be servop or joint.")
                if not .005 <= params["terminal_distance_m"] <= .05:
                    raise ValueError("terminal_distance_m must be in [0.005, 0.05].")
                if params["placement_radius_m"] > .03:
                    raise ValueError("placement_radius_m may not exceed 0.03.")
                for key in ("hold_on_contact", "retrace_lift", "direct_grasp", "flexible_placement",
                            "auto_axial_tracking", "reselect_on_stall", "fixed_target", "reuse_preflight"):
                    if type(params.get(key, False)) is not bool:
                        raise ValueError(f"ik_interp_mpc.{key} must be boolean.")
                if params["contact_limit_n"] <= params["contact_force_n"]:
                    raise ValueError("contact_limit_n must exceed the contact threshold.")
            if name != "ik_interp_mpc" and "max_correction_rad" in params:
                raise ValueError("Remove max_correction_rad. MPC now tracks the live TCP goal directly.")
            if name != "ik_interp_mpc" and params["position_response"] > 1:
                raise ValueError("MPC position_response must be in (0, 1].")
            if type(params["horizon"]) is not int or not 2 <= params["horizon"] <= 60:
                raise ValueError("MPC horizon must be an integer from 2 to 60.")
            if not .02 <= params["step_s"] <= .1:
                raise ValueError("MPC step_s must be between 0.02 and 0.10 seconds.")
        if name in SERVO_STRATEGIES:
            if params["stall_scale"] > 1:
                raise ValueError("Servo stall_scale must be in (0, 1].")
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
    if pipeline["grasp_generator"] == "preset" and pipeline["target_tracker"] not in CAD_TRACKERS:
        raise ValueError("Preset grasps require CAD registration.")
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
            if pipeline["target_tracker"] not in CAD_TRACKERS:
                target.pop("mesh", None)
            if multiple and pipeline["target_tracker"] in CAD_TRACKERS and not target.get("mesh"):
                raise ValueError("Each CAD target in a multi-object scene needs a mesh key.")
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
