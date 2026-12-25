"""Verify matched base-motion plans, closure evidence and paired denominators."""

import csv
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from visual_grasping.evaluation.fixtures import load_suite
from visual_grasping.evaluation.metrics import diagnostics
from visual_grasping.evaluation.motion import (
    BASE_PROFILES, BASE_SETTINGS, check_base_trial, command, periodic_plan, prepare_motion_scene,
    stationary, stop_command, validate_settings, verify,
)
from visual_grasping.evaluation.reporting import publish, strategy_pairs


@pytest.mark.parametrize("settings,expected", [
    ("", (0.001, 1e-14)),
    ('<option timestep="0.002" cone="elliptic" impratio="10"/>', (0.001, 1e-14)),
    ('<option timestep="0.0005" tolerance="1e-15"/>', (0.0005, 1e-15)),
])
def test_instrumented_contact_precision(tmp_path, settings, expected):
    """Keep the high-inertia fixture from relaxing contact accuracy, including at rest."""
    tree = ET.fromstring(f"""<mujoco>{settings}<worldbody><body name="dummy_link">
        <body name="base_link"><body><joint name="joint1"/></body></body>
        </body></worldbody><keyframe><key qpos=".2" qvel=".4"/></keyframe></mujoco>""")
    prepare_motion_scene(tree, tmp_path)
    option, = tree.findall("option")
    assert (float(option.get("timestep")), float(option.get("tolerance"))) == expected
    if "elliptic" in settings:
        assert option.get("cone") == "elliptic" and option.get("impratio") == "10"
    assert [joint.get("name") for joint in tree.iter("joint")] == ["evaluation_y", "evaluation_yaw", "joint1"]
    assert tree.find("keyframe/key").attrib == {"qpos": "0 0 .2", "qvel": "0 0 .4"}


@pytest.mark.parametrize("relative,support", [
    ("nova5_tabletop/generated/gso_tabletop/group_3.xml", "arm_pedestal"),
    ("robosuite_pick_place/generated/robosuite_pick_place/sorting.xml", "tabletop"),
])
def test_mount_filter_preserves_other_collisions(relative, support):
    """Verify both compiled scenes exclude exactly the bolted foot and its mounting face."""
    from pathlib import Path

    mj = pytest.importorskip("mujoco")
    scene = Path("sim/scenes/visual_grasping") / relative
    if not scene.is_file():
        pytest.skip("Build both benchmark scenes to check their compiled contact masks.")
    root = ET.parse(scene).getroot()
    prepare_motion_scene(root, scene.parent)
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    foot = model.geom("base_link_collision").id
    fixture = model.geom(support).id

    def pairs(kind, accepts):
        """Calculate symmetric contact eligibility for distinct geometry pairs."""
        directed = (kind[:, None] & accepts[None, :]) != 0
        return np.triu(directed | directed.T, 1)

    kind, accepts = model.geom_contype.copy(), model.geom_conaffinity.copy()
    permitted = pairs(kind, accepts)
    kind[[foot, fixture]] = accepts[[foot, fixture]] = 1
    original = pairs(kind, accepts)
    assert np.argwhere(original ^ permitted).tolist() == [sorted((foot, fixture))]
    assert not permitted[min(foot, fixture), max(foot, fixture)]
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, model.key("observe").id)
    for y, yaw in [(0., 0.), (.005, 1.), (-.005, -1.)]:
        data.joint("evaluation_y").qpos[0] = y
        data.joint("evaluation_yaw").qpos[0] = np.deg2rad(yaw)
        mj.mj_forward(model, data)
        assert all({c.geom1, c.geom2} != {foot, fixture} for c in data.contact)


def test_stationary_fixture_allows_contact_to_settle():
    """Reproduce the GSO sugar contact at low speed without ROS, perception or planning."""
    from pathlib import Path

    from visual_grasping.tool_geometry import gap_for_position, position_for_gap, tool_dimensions

    mj = pytest.importorskip("mujoco")
    folder = Path("sim/scenes/visual_grasping/nova5_tabletop/generated/gso_tabletop")
    scene = folder / "group_3.xml"
    if not scene.is_file():
        pytest.skip("Build the GSO benchmark scenes to exercise gripper contact.")
    root = ET.parse(scene).getroot()
    tool = tool_dimensions(root)
    prepare_motion_scene(root, folder)
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, model.key("observe").id)
    # Measured at the start of closure, preset_motion_v1 / sugar / mpc / trial 0.
    angles = [0.67617227, -1.87727995, 1.65218900, -1.32277575, 1.20023310, -4.85311536]
    for index, angle in enumerate(angles, 1):
        data.joint(f"joint{index}").qpos[0] = angle
        data.actuator(f"joint{index}_position").ctrl[0] = angle
    data.joint("sugar_free").qpos[:] = [
        0.62574625, 0.15066232, 0.06675331, 0.80051031, 0.00366522, 0.01990919, 0.59897699,
    ]
    jaw = data.joint("left_finger_joint")
    drive = data.actuator("gripper_close")
    dt = model.opt.timestep

    def step():
        """Hold the fixture at rest just like the evaluation plugin's pre-step callback."""
        data.qpos[:2] = 0
        data.qvel[:2] = 0
        mj.mj_step(model, data)

    for _ in range(round(.35 / dt)):
        step()
    for width in range(112, 40, -8):
        drive.ctrl[0] = position_for_gap(tool, width / 1000)
        for _ in range(round(.16 / dt)):
            step()
    for preload in (False, True):
        opening = gap_for_position(tool, jaw.qpos[0]) - .009 if preload else .040
        drive.ctrl[0] = position_for_gap(tool, opening)
        quiet = 0.
        for _ in range(round(10. / dt)):
            step()
            quiet = quiet + dt if abs(jaw.qvel[0]) <= .05 else 0.
            if quiet > .6:
                break
        assert quiet > .6, "Gripper contact failed to settle before the action deadline."
        assert gap_for_position(tool, jaw.qpos[0]) > opening + .0025
        target = model.body("sugar").id
        touching = {pad for pair in data.contact.geom for pad, other in (pair, pair[::-1])
                    if model.geom_bodyid[other] == target}
        assert {model.geom("left_pad").id, model.geom("right_pad").id} <= touching


@pytest.mark.parametrize("condition", BASE_PROFILES)
def test_periodic_motion(condition):
    """Verify the full waveform through a mid-cycle closure and the smooth return."""
    suite = load_suite("preset_motion_v1")
    assert suite["motion_conditions"] == ["static", "base_combined"]
    plan = periodic_plan(condition, 1., suite["base_disturbance"])
    assert command(plan).points[0].time_from_start.sec == 4
    stop = stop_command(plan, 10., 10_000_000_000)
    assert not stop.points and plan["stop_s"] == pytest.approx(10.08)
    t = np.arange(1., 11.2, .01)
    base = np.zeros((len(t), 8))
    base[:, 0], base[:, 4] = t, 1.
    assert stationary(base, 1., 11.)
    verify(plan, base)
    assert plan["confirmed_at_s"] is None
    phase = (t - 1.08).clip(0) * (np.pi / 2)
    v = (t - 10.08).clip(0, 1)
    wave = np.sin(phase)**3 * (1 - 10 * v**3 + 15 * v**4 - 6 * v**5)
    amplitude, yaw = BASE_PROFILES[condition]
    base[:, 2] = amplitude * wave
    base[:, 4], base[:, 7] = np.cos(np.deg2rad(yaw) * wave / 2), np.sin(np.deg2rad(yaw) * wave / 2)
    assert not stationary(base, 1., 11.)
    verify(plan, base)
    assert plan["confirmed_at_s"] >= 11.08
    verify(plan, base[(t < 6.) | (t > 6.2)])
    assert plan["confirmed_at_s"] is None
    base[t > 5.08, 2] = base[t > 5.08, 7] = 0.
    verify(plan, base)
    assert plan["confirmed_at_s"] is None


def test_motion_settings_and_early_exit():
    """Reject invalid triggers and distinguish early shutdown from closure."""
    for key, value in (("frequency_hz", 0.), ("translation_amplitude_m", float("nan")), ("end", "approach")):
        with pytest.raises(ValueError):
            validate_settings({**BASE_SETTINGS, key: value})
    plan = periodic_plan("base_translation", 0., BASE_SETTINGS)
    stop_command(plan, 2., None)
    assert plan["end_reason"] == "task_ended"
    assert plan["gripper_closed_ns"] is None


def test_closure_evidence():
    """Keep pre-motion failures and reject absent, late or mismatched closure evidence."""
    rest = np.zeros((101, 8))
    rest[:, 0] = np.arange(101) / 100
    rest[:, 4] = 1.
    initial = dict(stage="registration", success=False)
    assert check_base_trial(None, rest, False, initial, 0., 1.) == (True, None)
    assert check_base_trial(None, rest, True, initial, 0., 1.) == (None, None)
    task = dict(success=True, gripper_closed_ns=900_000_000)
    assert check_base_trial(None, rest, True, task, 0., 1.) == (False, False)
    record = dict(start_s=.2, stop_s=.98, gripper_closed_ns=900_000_000, confirmed_at_s=1.99)
    assert check_base_trial(record, rest, True, task, 0., 1.) == (True, True)
    for invalid in (dict(stop_s=.8), dict(gripper_closed_ns=None), dict(confirmed_at_s=None)):
        assert check_base_trial({**record, **invalid}, rest, True, task, 0., 1.) == (False, False)


def test_paired_motion_report(tmp_path):
    """Keep losses, gains, pre-motion failures and invalid evidence separate."""
    rows = []
    for strategy in ("ik_interp_mpc", "mpc"):
        for condition in ("static", "base_combined"):
            moving = condition != "static"
            for i in range(5):
                lift = (i in (1, 2)) if moving else (i != 2)
                ok = lift and (not moving or i != 1)
                item = dict(scene="scene", target="can", layout="layout", repeat=i, case_id=str(i),
                            job=f"{strategy}_{condition}", directory="trial", route="preset", strategy=strategy,
                            condition=condition, status="scored", success=ok, placed=ok, lifted=lift,
                            motion_triggered=moving and i != 3, motion_through_closure=moving and i < 3,
                            outcome="success" if ok else "approach", wrong_picks=0, disturbances=0)
                if moving and i == 3:
                    item.update(outcome="perception")
                if moving and i == 4:
                    item.update(status="unavailable", outcome="motion_unconfirmed")
                rows.append(item)
    assert len(strategy_pairs(rows)) == 10
    report = publish(tmp_path, "sway", rows)
    assert len(report["strategy_pairs"]) == 2
    scores = report["motion_pairs"]["preset / mpc / base_combined"]
    assert (scores["paired"], scores["unpaired"], scores["not_triggered"]) == (4, 1, 1)
    assert scores["lift"]["drop_pp"] == 25 and scores["strict"]["drop_pp"] == 50
    assert scores["lift"]["regressions"] == 2 and scores["lift"]["gains"] == 1
    assert scores["lift"]["failures"] == {"perception": 1, "approach": 1}
    with (tmp_path / "motion_pairs.csv").open() as stream:
        pairs = list(csv.DictReader(stream))
    assert len(pairs) == 10 and pairs[4]["lift_regression"] == ""
    assert pairs[1]["lift_regression"] == "False" and pairs[1]["strict_regression"] == "True"
    assert "motion_pairs.csv" in (tmp_path / "index.html").read_text()


def test_closure_diagnostics(tmp_path):
    """Evaluate the selected preset at the measured object pose, ignoring stale transforms."""
    reference = tmp_path / "reference.npz"
    np.savez(reference, arm=np.empty((0, 8)), can=[[1., .1, 0, 0, 1, 0, 0, 0], [2., .11, 0, 0, 1, 0, 0, 0]])
    initial, seed, measured = np.eye(4), np.eye(4), np.eye(4)
    initial[0, 3], seed[0, 3], measured[0, 3] = .1, .12, .132
    task = dict(capture_ns=10**9, gripper_closed_ns=2 * 10**9, closure_tcp_ns=2 * 10**9, closure_tcp=measured,
                preset=dict(planning_from_object=initial, raw_planning_from_object=initial),
                candidate=dict(initial_tcp=seed), reselections=[{}])
    metrics = diagnostics(task, reference, "can")
    assert metrics["reselection_count"] == 1
    assert metrics["closure_tcp_mm"] == pytest.approx(2.)
    task["closure_tcp_ns"] -= 100_000_000
    assert "closure_tcp_mm" not in diagnostics(task, reference, "can")
