"""Regression tests for benchmark resets, physical scoring and planning constraints."""

from copy import deepcopy
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from visual_grasping.evaluation.fixtures import signature as fixture_signature
from visual_grasping.evaluation.protocol import (
    BENCHMARK_CONTACT_OPTIONS, bin_boxes, identifier, layout_fingerprint, load_protocol, mesh_key,
    placement_xy, poses_for, session_prompt,
)
from visual_grasping.evaluation.scoring import aggregate, score_paths
from visual_grasping.interfaces import GraspCandidate
from visual_grasping.planning_execution.candidate_checks import grasp_options
from visual_grasping.planning_execution.planner import NoPlan, check_cartesian_sweep


@pytest.mark.parametrize("name,count", [("robosuite_pick_place", 4), ("gso_tabletop", 20)])
def test_asset_coverage(name, count):
    """Verify the phase-one manifests cover every requested target once."""
    spec = load_protocol(name)
    targets = [key for group in spec["layouts"].values() for key, obj in group.items() if "query" in obj]
    assert len(targets) == len(set(targets)) == count
    assert set(targets) == set(spec["assets"]["objects"])
    assert all(len(row["sha256"]) == 64 for row in spec["assets"]["objects"].values())


@pytest.mark.parametrize("name", ["robosuite_pick_place", "gso_tabletop"])
def test_benchmark_text_prompts(name):
    """Keep the distributed benchmarks independent of target locations and cameras."""
    for layout in load_protocol(name)["layouts"].values():
        for item in layout.values():
            if "query" in item:
                query = item["query"]
                assert set(query) == {"text"} and query["text"].strip()
                assert session_prompt(query) == query


def test_custom_image_prompt():
    """Preserve camera-specific point and box prompts in user-defined layouts."""
    query = {"text": "can", "pixel_uv": [32, 56], "box_xyxy": [18, 34, 50, 80]}
    assert session_prompt(query) == {"gemini305": query}


def test_repeatability():
    """Share one reset across targets and keep the nominal layout unchanged."""
    spec = load_protocol("gso_tabletop")
    before = deepcopy(spec)
    nominal = poses_for(spec, "group_1", 0)
    perturbed = poses_for(spec, "group_1", 1)
    assert spec == before
    assert nominal["dog"] == spec["layouts"]["group_1"]["dog"]["pose"]
    assert perturbed == poses_for(spec, "group_1", 1)
    assert perturbed != nominal and perturbed != poses_for(spec, "group_1", 2)
    for key in nominal:
        difference = np.abs(np.subtract(perturbed[key], nominal[key]))
        assert np.all(difference <= [0.002, 0.002, 3.0])


def test_layout_identity():
    """Changing physical poses requires a rebuild, editing a prompt does not."""
    spec = load_protocol("robosuite_pick_place")
    signature = layout_fingerprint(spec, "sorting")
    item = spec["layouts"]["sorting"]["can"]
    item["query"] = {"text": "can"}
    assert layout_fingerprint(spec, "sorting") == signature
    item["pose"][0] += 0.01
    assert layout_fingerprint(spec, "sorting") != signature
    assert mesh_key("robosuite", "can") == "robosuite_can"
    assert mesh_key("google_scanned_objects", "dog") == "gso_dog"
    with pytest.raises(ValueError):
        identifier("../other")


@pytest.mark.parametrize("field,old_value", [("impratio", "1"), ("timestep", "0.002")])
def test_contact_options_invalidate_layout(monkeypatch, field, old_value):
    """Require a rebuild when the friction settings or physics step change."""
    spec = load_protocol("gso_tabletop")
    signature = layout_fingerprint(spec, "group_1")
    monkeypatch.setitem(BENCHMARK_CONTACT_OPTIONS, field, old_value)
    assert layout_fingerprint(spec, "group_1") != signature


@pytest.mark.parametrize("name", ["robosuite_pick_place", "gso_tabletop"])
def test_observation_pose_preserves_frozen_objects(name):
    """Rebuild the observation keyframe without changing any sampled placements."""
    spec = load_protocol(name)
    layout = next(iter(spec["layouts"]))
    original = layout_fingerprint(spec, layout)
    frozen = fixture_signature(spec)
    spec["observation_joints_rad"] = [0.1] * 6
    assert fixture_signature(spec) == frozen
    assert layout_fingerprint(spec, layout) != original


def test_placement_zone_zero():
    """Disambiguate a numbered tray slot from the unnumbered tabletop deposit area."""
    root = ET.fromstring('<mujoco><worldbody><geom name="placement_marker" pos="1 2 0"/>'
                         '<geom name="placement_marker_0" pos="3 4 0"/></worldbody></mujoco>')
    assert np.array_equal(placement_xy(root), [1, 2])
    assert np.array_equal(placement_xy(root, 0), [3, 4])
    with pytest.raises(ValueError, match="placement_marker_2"):
        placement_xy(root, 2)


def test_pick_place_arena_identity():
    """Use upstream object IDs and invalidate the scene when its arm mount changes."""
    spec = load_protocol("robosuite_pick_place")
    zones = {name: row["zone"] for name, row in spec["layouts"]["sorting"].items()}
    assert zones == {"milk": 0, "bread": 1, "cereal": 2, "can": 3}
    signature = layout_fingerprint(spec, "sorting")
    spec["arena"]["base_xy_m"][0] += 0.01
    assert layout_fingerprint(spec, "sorting") != signature


def test_bin_boxes():
    """Transform nested tray contacts once without counting coincident visuals."""
    root = ET.fromstring("""
        <mujoco><worldbody>
          <body name="robosuite_arena" pos="0.25 0 -0.82">
            <body name="bin1" pos="0.1 -0.25 0.8">
              <geom group="0" type="box" pos="0 0 0" size="0.2 0.25 0.02"/>
              <geom group="1" type="box" pos="0 0 0" size="0.2 0.25 0.02"/>
            </body>
            <body name="bin2" pos="0.1 0.28 0.8">
              <geom group="0" type="box" pos="0 0 0.05" size="0.2 0.01 0.05"/>
            </body>
          </body>
        </worldbody></mujoco>
    """)
    floor, wall = bin_boxes(root)
    assert floor[0] == "bin1_floor"
    np.testing.assert_allclose(floor[1], [0.35, -0.25, -0.02])
    np.testing.assert_allclose(wall[1], [0.35, 0.28, 0.03])
    np.testing.assert_allclose(wall[2], [0.2, 0.01, 0.05])
    assert not list(bin_boxes(ET.fromstring("<mujoco><worldbody/></mujoco>")))


@pytest.mark.parametrize("lift,x,z,other,completed,success", [
    (0.18, 0.50, 0.00, 0, True, True),
    (0.18, 0.50, 0.00, 0, False, False),
    (0.18, 0.55, 0.00, 0, True, False),
    (0.18, 0.50, 0.03, 0, True, False),
    (0.18, 0.50, 0.00, 0.015, True, False),
    (0.18, 0.50, 0.00, 0.030, True, False),
    (0.05, 0.50, 0.00, 0, True, False),
    (0.46, 0.50, 0.00, 0, True, False),
])
def test_scoring(lift, x, z, other, completed, success):
    """Score actual displacements even when the task or the final pose looks successful."""
    paths = {
        "can": np.array([[0, 0, 0, 0], [1, 0, 0, lift], [2, x, 0, z]]),
        "milk": np.array([[0, 1, 0, 0], [1, 1, 0, other], [2, 1, 0, 0]]),
    }
    result = score_paths(paths, "can", [0.50, 0], completed)
    assert result["success"] is success
    assert bool(result["wrong_picks"]) == (other >= 0.020)
    assert bool(result["disturbed_objects"]) == (other > 0.010)


def test_unavailable_is_not_a_physical_attempt():
    """Report missing reviews separately and leave the unmeasured success rate empty."""
    missing = {"status": "unavailable", "outcome": "missing_library", "success": False}
    row = {"status": "scored", "outcome": "success", "success": True, "lifted": True,
           "placed": True, "wrong_picks": 0, "disturbances": 0}
    assert aggregate([missing])["success_rate"] is None
    summary = aggregate([missing, row])
    assert summary["success_rate"] == 1.0
    assert summary["attempted"] == 1 and summary["unavailable"] == 1


def test_cartesian_winding():
    """Detect a full revolution even after retiming spreads it over many small steps."""
    start = SimpleNamespace(joint_state=SimpleNamespace(name=["joint1", "joint2"], position=[-3.0, 1.0]))
    trajectory = SimpleNamespace(joint_names=["joint2", "joint1"], points=[
        SimpleNamespace(positions=[1.0, value]) for value in np.linspace(-3, 3, 101)])
    with pytest.raises(NoPlan, match="sweep"):
        check_cartesian_sweep(trajectory, start)
    trajectory.points = trajectory.points[:10]
    check_cartesian_sweep(trajectory, start)


def test_geometry_rejections_are_traceable():
    """Keep candidate numbers when every online proposal fails before MoveIt."""
    view = SimpleNamespace(planning_frame="base", stamp_ns=1)
    pose = np.diag([1.0, -1.0, -1.0, 1.0])
    proposals = [GraspCandidate(pose, "base", 1, 1.0, width) for width in (0.14, 0.06)]
    tool = {"min_gap_m": 0, "max_gap_m": 0.12}
    config = {"overhead_preference_weight": 0.2, "maximum_centering_adjustment_m": 0.025}
    reasons = []
    assert not list(grasp_options(proposals, np.ones(3), view, tool, config, reasons=reasons))
    assert reasons[0].startswith("1: opening") and reasons[1].startswith("2: centering")
