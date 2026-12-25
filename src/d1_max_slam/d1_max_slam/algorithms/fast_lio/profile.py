"""Select one FAST-LIO overlay and validate its sensor and save contracts."""

import os
from pathlib import Path


def use_tron2():
    """Return whether this shell targets the LimX mapping overlay."""
    variant = os.environ.get("D1_FAST_LIO_VARIANT", "tron2")
    if variant not in ("tron2", "hku"):
        raise ValueError("Choose D1_FAST_LIO_VARIANT=tron2 or hku.")
    return variant == "tron2"


def config_name():
    """Return the matching default parameter file, including for robot captures."""
    return "fast_lio.yaml" if use_tron2() else "fast_lio_hku.yaml"


def matching_overlay(prefix):
    """Reject the other fast_lio package before ROS silently ignores unknown keys."""
    share = Path(prefix) / "share/fast_lio/config"
    return share.is_dir() and (share / "rs_fairy.yaml").is_file() == use_tron2()


def validate_settings(settings):
    """Check the timed Airy input and the writer required by this implementation."""
    parser = settings["preprocess"]
    expected = 5 if use_tron2() else 2
    if (parser["lidar_type"], parser["timestamp_unit"], parser["scan_line"]) != (expected, 0, 96):
        raise ValueError(f"Airy requires lidar_type={expected}, timestamp_unit=0 and scan_line=96.")
    if settings["feature_extract_enable"] or settings["point_filter_num"] < 1:
        raise ValueError("Use direct FAST-LIO with feature_extract_enable=false and point_filter_num >= 1.")
    if not use_tron2():
        return
    save = settings["pcd_save"]
    if not (settings["publish"]["scan_publish_en"] and save["pcd_save_en"] and
            save["use_all_frames"] and save["interval"] == -1):
        raise ValueError("TRON2 dual-map export requires scan publication and all frames with interval=-1.")
    # This release reads the default 100 m without declaring preprocess.max_range.
    # Do not promise different limits in the map manifest.
    if parser["max_range"] != 100.0:
        raise ValueError("TRON2 v1.1.0 requires the default 100 m localization limit.")
    for radius in (settings["mapping"]["registration_max_range"], save["pct_max_range"]):
        if not parser["blind"] < radius <= parser["max_range"]:
            raise ValueError("Registration and PCT ranges must be inside the observation range.")
    if not settings.get("pct_map_file_path") or not settings.get("map_file_path"):
        raise ValueError("Provide paths for both TRON2 maps.")
