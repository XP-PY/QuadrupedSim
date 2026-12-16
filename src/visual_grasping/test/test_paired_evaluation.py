"""Regression tests for repeatable trials, evidence and paired reports."""

from copy import deepcopy
import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from visual_grasping.evaluation.fixtures import SUITES, case_id, load_suite, read_cases
from visual_grasping.evaluation.metrics import diagnostics, mask_metrics, pose_error, wilson
from visual_grasping.evaluation.pick_place import configure, reset_poses
from visual_grasping.evaluation.protocol import load_protocol
from visual_grasping.evaluation.reporting import module_dashboard, paired, publish


@pytest.mark.parametrize("name,count", [("paired_v1", 28), ("variation_v1", 240), ("pick_place_open_v1", 8)])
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
    result = publish(tmp_path, "example", rows)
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
