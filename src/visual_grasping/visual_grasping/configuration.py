"""Load tabletop settings from named YAML sections."""

from pathlib import Path

import yaml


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
    "graspgenx": {
        "port": "graspgenx_port",
        "samples": "graspgenx_samples",
        "max_candidates": "max_candidates",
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
    return config
