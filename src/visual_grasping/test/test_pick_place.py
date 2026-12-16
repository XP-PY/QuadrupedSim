"""Regression tests for single-object and multi-step PickPlace episodes without a simulator."""

from itertools import combinations
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from visual_grasping.evaluation.pick_place import (
    ZONES, bin_scores, configure, episode_metrics, episode_summary, random_single_targets, reset_poses,
)
from visual_grasping.evaluation.protocol import load_protocol, placement_xy


@pytest.fixture
def arena():
    """Provide only fixed arena geometry and free-body heights used by the evaluator."""
    root = ET.fromstring("""
        <mujoco><worldbody>
          <body name="robosuite_arena" pos="0.25 0 -0.82">
            <geom name="floor" pos="0 0 0"/>
            <body name="bin1" pos="0.1 -0.25 0.8">
              <geom group="0" type="box" pos="0 0 0" size="0.2 0.25 0.02"/>
            </body>
            <body name="bin2" pos="0.1 0.28 0.8">
              <geom group="0" type="box" pos="0 0 0" size="0.2 0.25 0.02"/>
            </body>
          </body>
          <geom name="placement_marker_0" pos="0.2525 0.1575 0"/>
          <geom name="placement_marker_1" pos="0.4475 0.1575 0"/>
          <geom name="placement_marker_2" pos="0.2525 0.4025 0"/>
          <geom name="placement_marker_3" pos="0.4475 0.4025 0"/>
        </worldbody></mujoco>
    """)
    for name in ZONES:
        ET.SubElement(root.find("worldbody"), "body", name=name, pos="0 0 0.04")
    return root


def test_random_layouts(arena):
    """Pair seeds across modes without overlaps, edge clipping, or nominal first trials."""
    spec = load_protocol("robosuite_pick_place")
    configure(spec, "sort", None, 42)
    radii = spec["evaluation"]["radius_m"]
    layouts = [reset_poses(spec, "sorting", repeat, arena) for repeat in range(100)]
    for poses in layouts:
        for name, (x, y, yaw) in poses.items():
            assert abs(x - 0.35) <= 0.145 - radii[name]
            assert abs(y + 0.25) <= 0.195 - radii[name]
            assert 0 <= yaw < 360
        for a, b in combinations(poses, 2):
            assert np.linalg.norm(np.subtract(poses[a][:2], poses[b][:2])) > radii[a] + radii[b]
    assert layouts[0] != layouts[1]
    configure(spec, "targeted", "random", 42)
    assert reset_poses(spec, "sorting", 0, arena) == layouts[0]
    configure(spec, "single", None, 42)
    isolated = reset_poses(spec, "sorting", 0, arena, "milk")
    assert isolated["milk"] == layouts[0]["milk"]
    assert all(isolated[name][3] == pytest.approx(-0.78) for name in ZONES if name != "milk")
    configure(spec, "sort", "random", 43)
    assert reset_poses(spec, "sorting", 0, arena) != layouts[0]
    configure(spec, "sort", "fixed", 42)
    assert reset_poses(spec, "sorting", 1, arena) == reset_poses(spec, "sorting", 0, arena)


def test_random_single_draws(arena):
    """Keep class draws reproducible, independent of placement and sampled with replacement."""
    spec = load_protocol("robosuite_pick_place")
    configure(spec, "random_single", None, 42)
    assert spec["evaluation"]["sampling"] == "random"
    draws = random_single_targets(spec, "sorting", 10)
    assert draws == ["milk", "bread", "milk", "milk", "cereal", "cereal", "bread", "milk", "cereal", "can"]
    poses = [reset_poses(spec, "sorting", i, arena, name) for i, name in enumerate(draws)]
    configure(spec, "single", "random", 42)
    for i, name in enumerate(draws):
        assert reset_poses(spec, "sorting", i, arena, name) == poses[i]
        assert [key for key, pose in poses[i].items() if len(pose) == 3] == [name]
    configure(spec, "random_single", "fixed", 42)
    assert random_single_targets(spec, "sorting", 4) == draws[:4]
    configure(spec, "random_single", "fixed", 43)
    assert random_single_targets(spec, "sorting", 10) != draws


def test_episode_counts(monkeypatch):
    """Count random draws per round and specified targets per class."""
    monkeypatch.syspath_prepend(str(Path("scripts/visual_grasping").resolve()))
    import benchmark

    names = list(ZONES)
    draws = ["milk", "milk", "can"]
    assert list(benchmark.planned_episodes(names, "random_single", 3, draws)) == [
        (0, ["milk"]), (1, ["milk"]), (2, ["can"])]
    assert list(benchmark.planned_episodes(names, "sort", 2, None)) == [(0, names), (1, names)]
    for mode in ("single", "targeted"):
        assert list(benchmark.planned_episodes(names, mode, 2, None)) == [
            (i, [name]) for i in range(2) for name in names]


def test_unavailable_draws(tmp_path, monkeypatch):
    """Record missing preset libraries without launching ROS, skipping or redrawing classes."""
    monkeypatch.syspath_prepend(str(Path("scripts/visual_grasping").resolve()))
    import benchmark

    def session(spec, layout, names, args, folder):
        """Point the preset route at an empty library for every target."""
        targets = [{"name": name, "mesh": f"robosuite_{name}"} for name in names]
        return None, {"targets": targets, "pipeline": {"preset": {"directory": str(folder)}}}, {}

    def library_directory(directory, tool):
        """Resolve the empty library without requiring a gripper model."""
        return Path(directory)

    monkeypatch.setattr(benchmark, "session", session)
    monkeypatch.setattr(benchmark, "library_directory", library_directory)
    spec = load_protocol("robosuite_pick_place")
    configure(spec, "random_single", None, 42)
    args = SimpleNamespace(mode="random_single", interactive=False, sampling="random", seed=42,
                           route="preset", strategy="open_loop", repetitions=4)
    draws = random_single_targets(spec, "sorting", args.repetitions)
    results = list(benchmark.run_layout(spec, "sorting", list(ZONES), args, tmp_path, draws))
    assert len(results) == len(draws)
    for i, (row, episode) in enumerate(results):
        assert row["target"] == episode["target"] == draws[i]
        assert row["repeat"] == episode["repeat"] == i
        assert row["outcome"] == "missing_library" and episode["status"] == "unavailable"
        assert (tmp_path / draws[i] / f"trial_{i:03d}" / "episode.json").is_file()


def test_invalid_protocol():
    """Reject incomplete sorting and stale pixel hints before launching the controllers."""
    spec = load_protocol("robosuite_pick_place")
    with pytest.raises(ValueError, match="four targets"):
        configure(spec, "sort", None, 42, "milk")
    with pytest.raises(ValueError, match="--target"):
        configure(spec, "random_single", None, 42, "milk")
    with pytest.raises(ValueError, match="robosuite_pick_place"):
        configure(load_protocol("gso_tabletop"), "random_single", None, 42)
    with pytest.raises(ValueError, match="robosuite_pick_place"):
        configure(load_protocol("gso_tabletop"), "single", None, 42)
    with pytest.raises(ValueError, match="nonnegative"):
        configure(spec, "sort", None, -1)
    spec["layouts"]["sorting"]["can"]["query"] = {"pixel_uv": [1, 2]}
    with pytest.raises(ValueError, match="text-only"):
        configure(spec, "targeted", "random", 42)
    with pytest.raises(ValueError, match="text-only"):
        configure(spec, "random_single", "fixed", 42)


@pytest.mark.parametrize("xyz,distance,expected", [
    ((0.2525, 0.1575, 0.072), 0.043, True),
    ((0.2525, 0.1575, 0.072), 0.042, False),
    ((0.2525, 0.1575, 0.080), 0.1, False),
    ((0.2525, 0.1575, -0.02), 0.1, False),
    ((0.35, 0.1575, 0.072), 0.1, False),
    ((0.2525, 0.28, 0.072), 0.1, False),
    ((0.4475, 0.1575, 0.072), 0.1, False),
    ((0.349, 0.1575, 0.072), 0.1, True),
])
def test_bin_score(arena, xyz, distance, expected):
    """Require a strict zone interior and TCP release at the same instant."""
    tcp = np.add(xyz, [0, 0, distance])
    assert bin_scores(arena, {"milk": xyz}, tcp)["milk"]["in_bin"] is expected


def test_final_simultaneous_occupancy():
    """Reject a displaced earlier deposit and distinguish missing samples from failures."""
    steps = [{"target": k, "status": "scored", "success": True, "disturbances": 0} for k in ZONES]
    bins = {k: {"in_bin": True} for k in ZONES}
    complete = episode_metrics(steps, ZONES, bins)
    assert complete["bin_success"] and complete["strict_success"]
    steps[0]["disturbances"] = 1
    disturbed = episode_metrics(steps, ZONES, bins)
    assert disturbed["bin_success"] and not disturbed["strict_success"]
    bins["milk"]["in_bin"] = False
    partial = episode_metrics(steps, ZONES, bins)
    assert not partial["bin_success"] and partial["remaining"] == ["milk"]
    missing = episode_metrics(steps, ZONES, {})
    assert missing["status"] == "unavailable"
    summary = episode_summary([complete, disturbed, partial, missing])
    assert summary["bin_success_rate"] == 2 / 3 and summary["strict_success_rate"] == 1 / 3
    assert summary["unavailable"] == 1 and summary["required"] == 12


@pytest.mark.parametrize("failure,budget,count", [("perception", 4, 4), ("generation", 5, 5), ("lift", 5, 1)])
def test_sort_loop(arena, tmp_path, monkeypatch, failure, budget, count):
    """Exercise one reset, bounded pre-motion retries and stopping after arm failures."""
    monkeypatch.syspath_prepend(str(Path("scripts/visual_grasping").resolve()))
    import benchmark

    spec = load_protocol("robosuite_pick_place")
    configure(spec, "sort", None, 42)
    targets = [{"name": k, "zone": item["zone"], **item["query"]}
               for k, item in spec["layouts"]["sorting"].items()]
    resets, calls = [], []
    samples = {name: [(0, 0, 0, 0)] for name in ZONES}

    def attempt(scene, generator, path, case, **kwargs):
        """Return synthetic task reports with one failed attempt before successful motions."""
        path.mkdir(parents=True)
        calls.append(case["expected"])
        assert len(kwargs["placed_boxes"]) == max(0, len(calls) - 2)
        assert set(case["query"]) == {"text"}
        ok = len(calls) > 1
        xy = placement_xy(arena, case["zone"]).tolist()
        if ok:
            samples[case["expected"]].append((1, *xy, 0.04))
        task = {"success": ok, "stage": "pick_place_complete" if ok else failure, "placement_xy_m": xy,
                "target_center_m": [0, 0, 0.04], "target_size_m": [0.05, 0.05, 0.08]}
        return {"success": ok, "task": task, "lifted": ok, "placed": ok, "lift_m": 0.18 if ok else 0,
                "placement_error_m": 0, "final_height_error_m": 0, "wrong_picks": [], "disturbed_objects": []}

    fake = SimpleNamespace(scene=arena, prepare=resets.append, attempt=attempt, samples=samples,
                           measured_tcp=lambda: [0, 0, 0.4])
    args = SimpleNamespace(route="preset", strategy="open_loop", benchmark=spec["name"],
                           mode="sort", max_attempts=budget, sampling="random")
    settings = {"pipeline": {"target_tracker": "foundationpose", "grasp_generator": "preset",
                             "target_selector": "depth_cluster"},
                "scene": "", "pipeline_config": "", "camera_model": "gemini305", "scene_sha256": "",
                "control_strategy": "open_loop"}
    rows = list(benchmark.run_episode(fake, spec, "sorting", targets, settings, args, tmp_path, 0))
    assert len(resets) == 1 and len(calls) == count
    assert calls == ["bread", "can", "milk", "cereal", "bread"][:count]
    assert [episode for _, episode in rows[:-1]] == [None] * (count - 1)
    assert rows[-1][1]["strict_success"] is (count == 5)


def test_service_outage_is_not_a_missed_detection(monkeypatch):
    """Exclude service outages while scoring normal negative predictions."""
    monkeypatch.syspath_prepend(str(Path("scripts/visual_grasping").resolve()))
    import benchmark

    pipeline = {"target_selector": "sam3", "grasp_generator": "preset"}
    task = {"stage": "perception", "success": False}

    def available(name, port, timeout_ms):
        """Simulate the SAM 3 endpoint without any sockets."""
        return name == "sam3" and port == 5557

    monkeypatch.setattr(benchmark, "healthy", available)
    benchmark.check_dependencies(pipeline, task)
    with pytest.raises(RuntimeError, match="Lost inference service"):
        benchmark.check_dependencies({**pipeline, "sam3_port": 5558}, task)
    with pytest.raises(RuntimeError, match="without a result"):
        benchmark.check_dependencies(pipeline, {})


def test_can_symmetry_preserves_tilt_and_translation():
    """Ignore cylinder spin while retaining actual tilt and center motion for the controller."""
    from scipy.spatial.transform import Rotation
    from visual_grasping.perception.target_tracking import TargetPose
    from visual_grasping.perception.target_tracking.symmetry import equivalent_pose

    spec = load_protocol("robosuite_pick_place")
    objects = spec["layouts"]["sorting"]
    assert {k for k, item in objects.items() if "symmetry" in item} == {"can"}
    seed = TargetPose(1, "dummy_link", "mesh", np.eye(4))
    transform = np.eye(4)
    tilt = Rotation.from_euler("x", 8, degrees=True)
    transform[:3, :3] = (tilt * Rotation.from_euler("z", 45, degrees=True)).as_matrix()
    transform[:3, 3] = [0.01, 0.02, 0.03]
    measured = TargetPose(2, "dummy_link", "mesh", transform)
    resolved = equivalent_pose(measured, objects["can"]["symmetry"], seed).planning_from_reference
    np.testing.assert_allclose(resolved[:3, :3], tilt.as_matrix(), atol=1e-10)
    np.testing.assert_allclose(resolved[:3, 3], transform[:3, 3])
