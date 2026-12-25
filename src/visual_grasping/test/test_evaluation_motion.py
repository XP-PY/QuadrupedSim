"""Check motion evidence and separate base-frame diagnostics from physical scores."""

import csv
import json

import numpy as np
import pytest

from visual_grasping.evaluation.motion import BASE_PROFILES, in_base, response, schedule, verify, write_report


def trace(plan):
    """Create a sampled world trace for the requested motion."""
    rows = np.zeros((int(100 * plan["duration_s"]) + 21, 8))
    rows[:, 0] = plan["requested_at_s"] + np.arange(len(rows)) / 100
    rows[:, 4] = 1
    return rows


def test_continuous_shift_rejects_teleport_and_missing_samples():
    """A final position alone cannot prove that the target moved smoothly."""
    plan = schedule("box", [0., .02], None, 0.)
    rows = trace(plan)
    u = (rows[:, 0] - plan["start_s"]).clip(0, 1)
    rows[:, 2] = .02 * (u > .5)
    verify(plan, rows)
    assert plan["confirmed_at_s"] is None
    rows[:, 2] = .02 * (10 * u**3 - 15 * u**4 + 6 * u**5)
    verify(plan, np.vstack((rows[:25], rows[50:])))
    assert plan["confirmed_at_s"] is None
    verify(plan, rows)
    assert plan["confirmed_at_s"] >= 1.08
    assert plan["range_y_mm"] == pytest.approx([0., 20.])


@pytest.mark.parametrize("profile", BASE_PROFILES)
def test_base_requires_both_extrema_and_return(profile):
    """Only a complete translation, yaw or combined cycle confirms the test."""
    plan = schedule("box", None, profile, 1.)
    base = trace(plan)
    verify(plan, base)
    assert plan["confirmed_at_s"] is None
    phase = np.clip((base[:, 0] - plan["start_s"]) / 4, 0, 1)
    scale = np.sin(phase * 2 * np.pi)**3
    y, yaw = BASE_PROFILES[profile]
    base[:, 2] = scale * y
    base[:, 4] = np.cos(np.deg2rad(scale * yaw) / 2)
    base[:, 7] = np.sin(np.deg2rad(scale * yaw) / 2)
    verify(plan, base[:-30])
    assert plan["confirmed_at_s"] is None
    verify(plan, base)
    assert plan["confirmed_at_s"] >= plan["start_s"] + 4
    assert plan["range_yaw_deg"] == pytest.approx([-yaw, yaw])
    assert plan["range_y_mm"] == pytest.approx([-y * 1000, y * 1000])


def test_reference_frame_changes_without_moving_world_objects():
    """Check inverse translation and yaw against a known stationary point."""
    base = np.array([[0, 0, .01, 0, np.sqrt(.5), 0, 0, np.sqrt(.5)]])
    world = np.array([[0, .4, .01, .05, 1, 0, 0, 0]])
    relative = in_base(world, base)
    np.testing.assert_allclose(relative[0, 1:4], [0., -.4, .05], atol=1e-12)
    np.testing.assert_allclose(relative[0, 4:], [np.sqrt(.5), 0., 0., -np.sqrt(.5)])
    np.testing.assert_allclose(world[0, 1:4], [.4, .01, .05])


def test_feedback_window_counts_distinct_new_images():
    """Exclude old images, repeated feedback and commands sent after the motion ends."""
    plan = schedule("box", [0., .02], None, .92)
    rows = trace(plan)
    rows[:, 2] = .02
    rows[0, 2] = 0.
    delta = np.eye(4)
    delta[1, 3] = .019
    tracking = dict(seed_stamp_ns=920000000, samples=[dict(stamp_ns=1200000000, motion_from_seed=delta)],
                    mpc_steps=[dict(stamp_ns=t * 1000000, observation_ns=obs * 1000000)
                               for t, obs in [(1100, 950), (1350, 1200), (1400, 1200), (2100, 1950)]])
    stats = response(plan, tracking, rows)
    assert stats["commands"] == 3
    assert stats["fresh_images"] == stats["aligned_images"] == 1
    assert stats["median_tracking_mm"] == pytest.approx(1.)


def test_paired_report_keeps_unavailable_trials_separate(tmp_path):
    """Check matched inputs and exclude invalid motion evidence from both rates."""
    data = dict(poses={}, query={}, camera_model="ideal", placement_xy_m=[.1, .2],
                requested_shift_xy_m=[0., .02], motion_confirmed=False, lifted=True, success=False)
    with (tmp_path / "summary.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["strategy", "route", "scene", "target", "condition", "status", "outcome"])
        for strategy in ("mpc", "ik_interp_mpc"):
            folder = tmp_path / strategy / "preset/ycb/mustard/shift_y20"
            folder.mkdir(parents=True)
            (folder / "evaluation.json").write_text(json.dumps(data))
            writer.writerow([strategy, "preset", "ycb", "mustard", "shift_y20",
                             "unavailable", "motion_unconfirmed"])
    summary = write_report(tmp_path)
    assert summary["mpc"]["unavailable"] == 1 and summary["mpc"]["lifted"] == 0
    (folder / "evaluation.json").write_text(json.dumps(dict(data, camera_model="gemini305")))
    with pytest.raises(ValueError, match="Unmatched inputs"):
        write_report(tmp_path)
