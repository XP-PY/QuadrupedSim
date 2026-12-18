"""Estimate effective D1 Max gains from a rosbag2 trial with MC motion IDs.

Use disjoint --fit-window START END arguments in seconds from the first paired
feedback receipt. All other eligible samples are held out. Never edits the YAML.
"""

import argparse
import json
from pathlib import Path

import numpy as np
from check_d1_actuators import D1MaxActuators, bench_spec, predict_effort
from scipy.optimize import least_squares

from rl_locomotion.recordings import (
    GUARD_S,
    MAX_INTERVAL_NS,
    MOTIONS,
    Recording,
    read_recording,
)


def split_pairs(rec: Recording, windows: list[list[float]]) -> tuple[np.ndarray, np.ndarray]:
    """Split by time with a guard and keep both samples of a pair on the same side."""
    train = np.zeros(len(rec.time), dtype=bool)
    safe = np.ones(len(rec.time), dtype=bool)
    last = -1.0
    for start, end in sorted(windows):
        if not (np.isfinite([start, end]).all() and 0 <= start < end and start >= last):
            raise ValueError("Fit windows must be finite, nonnegative and disjoint.")
        last = end
        train |= (rec.time >= start) & (rec.time < end)
        if start > 0:
            safe &= np.abs(rec.time - start) > GUARD_S
        safe &= np.abs(rec.time - end) > GUARD_S
    idx = rec.pairs
    idx = idx[safe[idx] & safe[idx - 1] & (train[idx] == train[idx - 1])]
    if not train[idx].any() or train[idx].all():
        raise ValueError("Provide fit windows leaving usable training and validation pairs.")
    return idx, train[idx]


def estimate(design: np.ndarray, target: np.ndarray) -> np.ndarray | None:
    """Fit nonnegative PD gains with soft L1 loss, rejecting rank-deficient data."""
    if not len(target):
        return None
    start, _, rank, _ = np.linalg.lstsq(design, target, rcond=None)
    if rank != design.shape[1]:
        return None
    # Keep near-zero residuals quadratic and reduce the weight of transient spikes.
    result = least_squares(
        lambda gains: design @ gains - target,
        np.maximum(start, 0.0),
        bounds=(0.0, np.inf),
        loss="soft_l1",
        f_scale=0.1,
    )
    if not result.success:
        raise RuntimeError(result.message)
    return result.x


def score(design: np.ndarray, target: np.ndarray, gains: np.ndarray | None) -> float | None:
    """Return pooled nominal effort RMSE or None when there is no comparison."""
    if not len(target) or gains is None:
        return None
    return float(np.sqrt(np.mean((design @ gains - target) ** 2)))


def fit_group(
    cmd: np.ndarray,
    state: np.ndarray,
    train: np.ndarray,
    baseline: dict,
    configured: dict,
    prediction: np.ndarray,
) -> dict:
    """Pool the four equivalent axes, subtracting echo feedforward exactly once.

    Commands and states have shape (frames, 3, 4). The prediction contains
    four Sim2Motor outputs per validation frame. Wheel feedback uses velocity
    error only. The estimated feedforward ratio checks echo classification
    independently of measured effort.
    """
    wheel = "kp" not in baseline
    keys = ("kd",) if wheel else ("kp", "kd")
    # Shape the data as frames by axes by predictors before splitting.
    columns = slice(1 if wheel else 0, 2)
    design = (cmd[:, columns] - state[:, columns]).transpose(0, 2, 1)
    target = state[:, 2] - cmd[:, 2]
    x = design[train].reshape(-1, len(keys))
    y = target[train].ravel()
    xt = design[~train].reshape(-1, len(keys))
    yt = target[~train].ravel()
    gains = estimate(x, y)
    initial = np.array([baseline[k] for k in keys])
    error = prediction - state[~train, 2]
    result = {
        "fit_frames": int(train.sum()),
        "validation_frames": int((~train).sum()),
        "baseline": dict(zip(keys, initial.tolist())),
        "fitted": dict(zip(keys, gains.tolist())) if gains is not None else None,
        "configured": {key: configured[key] for key in keys},
        "fit_rmse": score(x, y, gains),
        "validation_rmse": {
            "baseline": score(xt, yt, initial),
            "fitted": score(xt, yt, gains),
            "configured": float(np.sqrt(np.mean(error**2))) if error.size else None,
        },
    }
    if wheel:
        speed, ff = cmd[train, 1].ravel(), cmd[train, 2].ravel()
        norm = speed @ speed
        result["echo_ff_per_rad_s"] = float(speed @ ff / norm) if norm > 0 else None
    return result


def analyze(drives: D1MaxActuators, rec: Recording, windows: list[list[float]]) -> dict:
    """Report gain candidates for both echo alignments on common eligible pairs."""
    if not rec.has_motion:
        raise ValueError("Gain identification requires recorded /robot_control_server/mc_state.")
    idx, train = split_pairs(rec, windows)
    report = {
        "fit_windows_s": windows,
        "guard_s": GUARD_S,
        "matched": len(rec.time),
        "unmatched": rec.unmatched,
        "gaps": int((np.diff(rec.stamps) > MAX_INTERVAL_NS).sum()),
        "ambiguous_wheel_frames": int((rec.wheel == "").sum()),
        "excluded_motion_frames": int((rec.motion == "").sum()),
        "eligible_pairs": len(rec.pairs),
        "fit_pairs": int(train.sum()),
        "validation_pairs": int((~train).sum()),
        "alignments": {},
    }
    for alignment, shift in (("previous", 1), ("same", 0)):
        results = {}
        prediction = predict_effort(drives, rec, idx[~train], previous=bool(shift))
        for motion in MOTIONS.values():
            selected = rec.motion[idx] == motion
            if not selected.any():
                continue
            groups = {}
            for group, base in drives.leg_gains.items():
                axes = drives.groups == group
                rows = idx[selected]
                groups[group] = fit_group(
                    rec.cmd[rows - shift][:, :, axes],
                    rec.state[rows][:, :, axes],
                    train[selected],
                    base,
                    drives.motion_gains[motion][group],
                    prediction[selected[~train]][:, axes],
                )
            for label, base in drives.wheel_modes.items():
                mask = selected & (rec.wheel[idx - shift] == label)
                rows = idx[mask]
                groups[f"wheel_{label}"] = fit_group(
                    rec.cmd[rows - shift][:, :, drives.wheels],
                    rec.state[rows][:, :, drives.wheels],
                    train[mask],
                    base,
                    base,
                    prediction[mask[~train]][:, drives.wheels],
                )
            results[motion] = groups
        report["alignments"][alignment] = results
    return report


def main() -> None:
    """Fit one trial and save a new JSON report without changing drive settings."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True, type=Path, help="Path to trial_*/bag.")
    parser.add_argument(
        "--fit-window",
        nargs=2,
        type=float,
        action="append",
        metavar=("START", "END"),
        required=True,
        help="Fit interval in seconds. Repeat for additional intervals.",
    )
    parser.add_argument("--output", required=True, type=Path, help="New JSON report path.")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new --output file to preserve existing results.")
    drives = D1MaxActuators(bench_spec().compile())
    rec = read_recording(args.bag, drives)
    report = analyze(drives, rec, args.fit_window)
    report["trial"] = args.bag.parent.name
    text = json.dumps(report, indent=2, allow_nan=False)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        stream.write(text + "\n")
    print(f"Fit pairs: {report['fit_pairs']}  Validation pairs: {report['validation_pairs']}")
    for alignment, motions in report["alignments"].items():
        for motion, groups in motions.items():
            for group, row in groups.items():
                gains = row["fitted"]
                summary = (
                    "unavailable"
                    if gains is None
                    else " ".join(f"{key}={value:.4f}" for key, value in gains.items())
                )
                print(f"{alignment:8} {motion:9} {group:11} {summary}")
    print(f"Saved {args.output}")


if __name__ == "__main__":
    main()
