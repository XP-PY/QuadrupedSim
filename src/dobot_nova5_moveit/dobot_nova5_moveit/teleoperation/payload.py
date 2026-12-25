"""Load Nova 5 tool data for checked enable."""

import math
from pathlib import Path

import yaml


def session_profile(path, *, linked, live):
    """Prefer an explicit tool file and require a local calibration for linked live use."""
    if path or not linked:
        return path
    profile = Path.home() / ".config/dobot_nova5/ctag2f120d_418_01.yaml"
    if profile.is_file():
        return str(profile)
    if live:
        raise ValueError(f"Missing calibrated gripper payload at {profile}. Supply payload_file:=<calibrated.yaml> or run mode:=preview for read-only checks.")
    return ""


def load_payload(path, live):
    """Read kg and flange-frame mm, keeping model-only values out of live sessions."""
    if not path:
        return None
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict) or data.get("source") not in ("simulation", "commissioned"):
        raise ValueError("Expected a simulation or commissioned payload profile.")
    if live and data["source"] != "commissioned":
        raise ValueError("Simulation payloads are for preview only. Use calibrated tool data.")
    center = data.get("center_mm")
    if not isinstance(center, list) or len(center) != 3:
        raise ValueError("Expected three flange-frame center coordinates in mm.")
    values = (data.get("mass_kg"), *center)
    if not all(type(v) in (float, int) and math.isfinite(v) for v in values):
        raise ValueError("Payload values must be finite numbers.")
    if not 0 < values[0] <= 5 or not any(center) or max(map(abs, center)) > 999:
        # The pinned SDK omits isCheck if all center coordinates are zero.
        raise ValueError("Invalid Nova 5 payload or missing gripper center offset.")
    return tuple(map(float, values))


def bare_arm_conflict(frame):
    """Flag a nonempty controller load only when running without a tool profile."""
    return getattr(frame, "expected_payload", None) is None and not frame.unloaded
