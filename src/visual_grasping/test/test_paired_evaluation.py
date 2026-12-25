"""Regression tests for repeatable trials, evidence and paired reports."""

from copy import deepcopy
import csv
import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from visual_grasping.evaluation.fixtures import SUITES, case_id, load_suite, read_cases
from visual_grasping.evaluation import matrix
from visual_grasping.evaluation.metrics import diagnostics, mask_metrics, pose_error, wilson
from visual_grasping.evaluation.pick_place import configure, reset_poses
from visual_grasping.evaluation.protocol import apply_prompt_profile, layout_fingerprint, load_protocol, session_prompt
from visual_grasping.evaluation.reporting import module_dashboard, paired, publish, strategy_pairs


def test_preset_tracker_preserves_scene_identity(tmp_path, monkeypatch):
    """Changing the CAD tracker must leave the fixture and the online route untouched."""
    scene = tmp_path / "scene.xml"
    scene.write_text("<mujoco/>", encoding="utf-8")

    def scene_path(spec, layout):
        """Use an asset-free file when hashing the fixed test scene."""
        return scene

    monkeypatch.setattr(matrix, "scene_path", scene_path)
    spec = {"layouts": {"table": {"box": {"query": {"text": "box"}}}}}
    layouts = {"table": [{"box": [0.4, 0, 0]}]}
    suite = dict(routes=["preset", "point2pose"], camera_model="gemini305", strategies=["ik_interp_mpc"])
    sets = {"sample": (spec, layouts)}
    default, online = matrix.schedule(suite, sets)
    for tracker in ("foundationpose", "m3t"):
        preset, unchanged = matrix.schedule(dict(suite, preset_tracker=tracker), sets)
        assert preset == dict(default, tracker=tracker)
        assert unchanged == online
    fixed, = matrix.schedule(dict(suite, routes=["preset"], fixed_target=True), sets)
    assert fixed == dict(default, fixed_target=True)


def test_approach_pairs_keep_missing_trials_separate():
    """Compare controllers within one route without turning missing results into losses."""
    strategies = load_suite("preset_control_v1")["strategies"]
    assert strategies == ["ik_interp_mpc", "mpc", "curobo_mpc"]
    case = dict(scene="gso_tabletop", route="preset", case_id="a", target="dog",
                layout="group_1", repeat=0, status="scored", outcome="success")
    rows = [dict(case, strategy=name, lifted=True, success=(i == 0)) for i, name in enumerate(strategies)]
    assert not strategy_pairs(rows[:1])
    rows[2]["status"] = "unavailable"
    pairs = strategy_pairs(rows + [dict(rows[0], route="point2pose")])
    assert len(pairs) == 3
    assert [p["lifted"] for p in pairs] == ["both", "unpaired", "unpaired"]
    assert [p["success"] for p in pairs] == ["first_only", "unpaired", "unpaired"]
    assert (pairs[0]["first_strategy"], pairs[0]["second_strategy"]) == tuple(strategies[:2])
    assert strategy_pairs([dict(rows[0], strategy="legacy_mpc"), *rows[1:]]) == pairs
    with pytest.raises(ValueError, match="Duplicate"):
        strategy_pairs(rows + rows)


@pytest.mark.parametrize("name,count", [
    ("paired_v1", 28), ("preset_control_v1", 28), ("variation_v1", 240), ("pick_place_open_v1", 8),
])
def test_fixtures(name, count):
    """Keep frozen cases readable without downloaded meshes or a simulator."""
    suite = load_suite(name)
    total = 0
    path = SUITES / suite["fixtures"]
    for benchmark, repetitions in suite["benchmarks"].items():
        spec = load_protocol(benchmark)
        configure(spec, "targeted", "random", suite["seed"])
        layouts = read_cases(path, spec, repetitions)
        for key, placements in layouts.items():
            assert len(placements) == repetitions
            total += repetitions * len(spec["layouts"][key])
        edited = deepcopy(spec)
        first = next(iter(edited["layouts"].values()))
        next(iter(first.values()))["query"]["text"] = "altered"
        with pytest.raises(ValueError, match="inputs changed"):
            read_cases(path, edited, repetitions)
        with pytest.raises(ValueError, match="Repetition"):
            read_cases(path, spec, repetitions + 1)
        configure(spec, "targeted", "random", suite["seed"] + 1)
        with pytest.raises(ValueError, match="matching"):
            read_cases(path, spec, repetitions)
    assert total == count


def test_prompt_profile_preserves_frozen_poses_and_other_cues():
    """Apply text overrides only after validating the unmodified scene definition."""
    suite = load_suite("variation_v1")
    name = "robosuite_pick_place"
    spec = load_protocol(name)
    configure(spec, "targeted", "random", suite["seed"])
    placements = read_cases(SUITES / suite["fixtures"], spec, suite["benchmarks"][name])
    spec["layouts"]["sorting"]["bread"]["query"]["pixel_uv"] = [30, 40]
    original = deepcopy(spec)
    apply_prompt_profile(spec, "wrist_v1")
    for key, item in spec["layouts"]["sorting"].items():
        assert item["pose"] == original["layouts"]["sorting"][key]["pose"]
    assert spec["layouts"]["sorting"]["bread"]["query"] == {"text": "small brown block", "pixel_uv": [30, 40]}
    assert spec["layouts"]["sorting"]["can"] == original["layouts"]["sorting"]["can"]
    assert len(placements["sorting"]) == 10
    apply_prompt_profile(original, "wrist_v1", fallback=True)
    prompt = session_prompt(original["layouts"]["sorting"]["bread"]["query"])
    assert prompt["gemini305"] == {"text": "brown double block", "fallback_text": "small brown block",
                                   "pixel_uv": [30, 40]}
    with pytest.raises(ValueError, match="Invalid text override"):
        apply_prompt_profile(spec, "candidates")
    with pytest.raises(ValueError, match="Invalid benchmark identifier"):
        apply_prompt_profile(spec, "../wrist_v1")


def test_tabletop_setback_preserves_placements():
    """Shift nominal, jittered and frozen tabletop placements once and keep the same fixture file."""
    suite = load_suite("paired_v1")
    spec = load_protocol("gso_tabletop")
    path = SUITES / suite["fixtures"]
    configure(spec, "targeted", "random", suite["seed"])
    original = dict(spec, base_setback_m=0.0)
    shifted = dict(spec, base_setback_m=0.05)
    assert layout_fingerprint(original, "group_1") != layout_fingerprint(shifted, "group_1")
    frozen = read_cases(path, original, 1)["group_1"][0]
    moved = read_cases(path, shifted, 1)["group_1"][0]
    for name, pose in frozen.items():
        np.testing.assert_allclose(np.subtract(moved[name], pose), [0.05, 0, 0], atol=1e-12)
    for sampling in ("fixed", "jitter"):
        configure(spec, "targeted", sampling, 42)
        before = reset_poses(original, "group_1", 1, None)
        after = reset_poses(shifted, "group_1", 1, None)
        for name, pose in before.items():
            np.testing.assert_allclose(np.subtract(after[name], pose), [0.05, 0, 0], atol=1e-12)


def test_tabletop_sampling(tmp_path, monkeypatch):
    """Sample non-overlapping footprints without looking at masks or arm reach."""
    spec = load_protocol("gso_tabletop")
    configure(spec, "targeted", "random", 123)
    monkeypatch.chdir(tmp_path)
    for key in spec["layouts"]["group_1"]:
        folder = Path("sim/objects/google_scanned_objects") / key
        folder.mkdir(parents=True)
        meta = {"sha256": spec["assets"]["objects"][key]["sha256"], "size_m": [0.05, 0.07, 0.1]}
        (folder / "metadata.json").write_text(json.dumps(meta))
    layouts = [reset_poses(spec, "group_1", i, None) for i in range(12)]
    assert layouts[0] == reset_poses(spec, "group_1", 0, None)
    assert layouts[0] != layouts[1]
    for row in layouts:
        limits = np.array(spec["evaluation"]["random_bounds_m"])
        limits[:, 0] += spec.get("base_setback_m", 0.0)
        boxes = []
        for x, y, yaw in row.values():
            half = np.abs(Rotation.from_euler("z", yaw, degrees=True).as_matrix()[:2, :2]) @ [0.025, 0.035]
            xy = np.array([x, y])
            assert (xy - half >= limits[0]).all() and (xy + half <= limits[1]).all()
            for center, radius in boxes:
                assert (np.abs(xy - center) >= radius + half + spec["evaluation"]["minimum_gap_m"]).any()
            boxes.append((xy, half))
    spec["layouts"]["group_1"]["dog"]["query"] = {"pixel_uv": [0, 0]}
    with pytest.raises(ValueError, match="text-only"):
        configure(spec, "targeted", "random", 123)


def test_masks_and_coverage():
    """Distinguish a miss, partial coverage and a completely hidden reference."""
    truth = np.array([[True, True], [False, False]])
    predicted = np.array([[True, False], [False, False]])
    assert mask_metrics(predicted, truth)["mask_pass"]
    assert mask_metrics(np.empty((0, 0)), truth)["mask_iou"] == 0
    assert mask_metrics(predicted, np.zeros_like(truth))["mask_iou"] is None
    assert wilson(0, 0) is None
    assert wilson(0, 8)[1] == pytest.approx(0.32441, abs=1e-4)
    assert wilson(4, 8)[1] == pytest.approx(1 - wilson(4, 8)[0])


def test_static_and_moving_pose_errors(tmp_path):
    """Apply motion to the initial object frame, dropping unsynchronized observations."""
    rotation = np.eye(4)
    rotation[:3, :3] = Rotation.from_euler("z", 90, degrees=True).as_matrix()
    assert pose_error(rotation, np.eye(4), "axial")[1] == 0
    assert pose_error(rotation, np.eye(4))[1] == pytest.approx(90)
    pose = np.eye(4)
    pose[0, 3] = 0.501
    delta = np.eye(4)
    delta[0, 3] = 0.02
    path = tmp_path / "reference.npz"
    np.savez(path, arm=np.empty((0, 8)), can=[[1, 0.5, 0, 0, 1, 0, 0, 0], [2, 0.52, 0, 0, 1, 0, 0, 0]])
    samples = [{"stamp_ns": s * 10**9, "motion_from_seed": delta.tolist(), "age_s": 0.1} for s in (2, 4)]
    task = {"capture_ns": 10**9, "tracking": {"samples": samples},
            "preset": {"raw_planning_from_object": pose.tolist()}}
    result = diagnostics(task, path, "can")
    assert result["registration_mm"] == pytest.approx(1.0)
    assert result["tracking_mm"] == pytest.approx(0)
    assert result["tracking_scored"] == 1 and result["tracking_valid"] == 2


def test_paired_report(tmp_path):
    """Reject duplicates, exclude outages and keep explanatory text escaped."""
    rows = []
    for target in ("one", "two"):
        uid = case_id("scene", "layout", 0, "targeted", 1, "sha", "ideal", {"expected": target})
        for route in ("preset", "point2pose"):
            success = route == "preset"
            row = dict(job=route, route=route, case_id=uid, directory="trial", scene="scene", strategy="open_loop",
                       layout="layout", repeat=0, target=target, status="scored", success=success, planned=success,
                       outcome="success" if success else "approach", lifted=success, placed=success,
                       wrong_picks=0, disturbances=0, error="<failure>")
            rows.append(row)
    rows[-1].update(status="unavailable", outcome="execution_error")
    rows[0]["directory"] = "planned"
    (tmp_path / "planned").mkdir()
    request = {"segment": "pregrasp", "success": False, "start": {"contacts": [["Link6", "bin"]]}}
    task = {"planning": [request, {"segment": "transfer", "success": True}], "path_mode": "hybrid"}
    (tmp_path / "planned/evaluation.json").write_text(json.dumps({"task": task}))
    result = publish(tmp_path, "example", rows)
    assert result["planning_requests"] == 2
    assert "planning.csv" in (tmp_path / "index.html").read_text()
    with (tmp_path / "planning.csv").open() as stream:
        first, second = csv.DictReader(stream)
    assert json.loads(first["start"]) == request["start"]
    assert second["case_id"] == rows[0]["case_id"] and second["order"] == "2"
    assert result["jobs"]["point2pose"]["attempted"] == 1
    assert result["jobs"]["point2pose"]["coverage"] == 0.5
    assert result["pairs"]["scene / open_loop"] == {"preset_only": 1, "unpaired": 1}
    assert "&lt;failure&gt;" in (tmp_path / "index.html").read_text()
    with pytest.raises(ValueError, match="Duplicate"):
        paired(rows + rows[:1])


def test_module_dashboard(tmp_path):
    """Keep failed probes visible and avoid fabricating an image for missing data."""
    summary = {"scene": {"requested": 2, "selection_available": 1, "selection_pass": 1,
                         "outcomes": {"unique": 1, "unavailable": 1},
                         "preset": {"available": 1, "has_feasible_grasp": 0}}}
    rows = [dict(scene="scene", layout="a", repeat=i, target="mug", text="<prompt>") for i in range(2)]
    rows[0].update(selection="unique", mask_iou=0.85, preset_candidates=3, preset_feasible=0)
    rows[1].update(selection_error="<error>")
    path = tmp_path / "scene/a/mug_000.png"
    path.parent.mkdir(parents=True)
    path.touch()
    module_dashboard(tmp_path, summary, rows)
    html = (tmp_path / "index.html").read_text()
    assert "0/3" in html and "1/2" in html and "&lt;prompt&gt;" in html and "&lt;error&gt;" in html
    assert "mug_000.png" in html and "mug_001.png" not in html
