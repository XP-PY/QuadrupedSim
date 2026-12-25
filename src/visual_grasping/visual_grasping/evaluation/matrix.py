"""Define paired experiments and match scored trials to their original requests."""

from hashlib import sha256
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from .fixtures import SUITES, case_id, read_cases
from .pick_place import configure
from .protocol import apply_prompt_profile, layout_fingerprint, load_protocol, scene_path


def datasets(suite):
    """Load every frozen fixture and reject stale scene geometry before any trials."""
    sets = {}
    for name, repetitions in suite["benchmarks"].items():
        spec = load_protocol(name)
        configure(spec, "targeted", "random", suite["seed"])
        frozen = read_cases(SUITES / suite["fixtures"], spec, repetitions)
        if suite.get("prompt_profile"):
            apply_prompt_profile(spec, suite["prompt_profile"], fallback=suite.get("prompt_fallback", False))
        for layout in frozen:
            if ET.parse(scene_path(spec, layout)).getroot().get("model") != layout_fingerprint(spec, layout):
                raise ValueError(f"Rebuild stale scene: {name}/{layout}.")
        sets[name] = (spec, frozen)
    return sets


def schedule(suite, sets):
    """Enumerate the full denominator including tasks that may never be launched."""
    rows = []
    for name, (spec, frozen) in sets.items():
        for layout, placements in frozen.items():
            scene_sha = sha256(scene_path(spec, layout).read_bytes()).hexdigest()
            for repeat, poses in enumerate(placements):
                for target, item in spec["layouts"][layout].items():
                    if "query" not in item:
                        continue
                    case = {"expected": target, "poses": poses, "active_objects": list(poses),
                            "zone": item.get("zone"), "query": item["query"]}
                    uid = case_id(name, layout, repeat, "targeted", 1, scene_sha, suite["camera_model"], case)
                    for strategy in suite["strategies"]:
                        for route in suite["routes"]:
                            job = f"{name}_{route}_{strategy}"
                            row = {"job": job, "scene": name, "layout": layout, "target": target,
                                   "repeat": repeat, "route": route, "strategy": strategy,
                                   "camera_model": suite["camera_model"], "case_id": uid, "scene_sha256": scene_sha}
                            if route == "preset" and suite.get("preset_tracker"):
                                # The tracker is an execution option, not part of the frozen scene identity.
                                row["tracker"] = suite["preset_tracker"]
                            if route == "preset" and suite.get("fixed_target"):
                                row["fixed_target"] = True
                            if "motion_conditions" not in suite:
                                rows.append(row)
                            else:
                                for condition in suite["motion_conditions"]:
                                    rows.append(dict(row, job=f"{job}_{condition}", condition=condition,
                                                     **suite["base_disturbance"]))
    return rows


def collect(root, plan, sets, videos=False):
    """Review recorded attempts without treating absent rows as algorithm failures.

    A run is comparable only if its actual scene, prompt, poses, route and
    controller match the planned trial. Missing or conflicting trials remain
    in the availability denominator.
    """
    from .replay import viewer

    results = []
    instrumented = any("condition" in row for row in plan)
    for name, (spec, layouts) in sets.items():
        for layout in layouts:
            with viewer(scene_path(spec, layout), motion_tests=instrumented) as review:
                for expected in plan:
                    if expected["scene"] != name or expected["layout"] != layout:
                        continue
                    prefix = Path(expected["job"]) / layout / expected["target"] / f"trial_{expected['repeat']:03d}"
                    directory = root / prefix
                    path = directory / "evaluation.json"
                    row = {**expected, "directory": prefix.as_posix(), "status": "unavailable"}
                    results.append(row)
                    if not path.is_file():
                        row["outcome"] = "missing_result"
                        continue
                    attempt = json.loads(path.read_text(encoding="utf-8"))
                    if attempt.get("status") == "unavailable":
                        metrics = attempt.get("metrics", {})
                        row.update(outcome=attempt["outcome"], error=attempt.get("error", metrics.get("error", "")))
                        for key in ("motion_triggered", "motion_confirmed", "motion_through_closure"):
                            if key in metrics:
                                row[key] = metrics[key]
                        continue
                    actual = attempt["metrics"]
                    case = {key: attempt[key] for key in ("expected", "poses", "active_objects", "zone", "query")}
                    fingerprint = case_id(name, layout, attempt["repeat"], attempt["mode"], attempt["step"],
                                          attempt["scene_sha256"], attempt["camera_model"], case)
                    if (fingerprint != expected["case_id"] or any(actual.get(k) != v for k, v in expected.items()
                                                                 if k != "job")):
                        raise ValueError(f"Attempt does not match the fixed test set: {path}")
                    row.update(actual, directory=prefix.as_posix())
                    try:
                        row.update(review.review(directory, expected["target"], video=False))
                    except (OSError, KeyError, ValueError) as error:
                        row["review_error"] = str(error)
                    if videos and not row["success"] and not (directory / "replay.mp4").is_file():
                        try:
                            review.review(directory, expected["target"], video=True)
                        except (OSError, KeyError, ValueError, RuntimeError) as error:
                            row["video_error"] = str(error)
    return results
