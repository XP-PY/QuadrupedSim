"""Compare independent wheel predictions against D1 Max ROS 2 recordings.

Install src/rl_locomotion/requirements-replay.txt in the project environment.
Run from the repository root after generating the joint mapping:
    python scripts/rl_locomotion/analyze_d1_wheels.py --capture-root "$CAPTURE_ROOT"
The first trial in name order is used for calibration only. The remaining
recordings are held out for the two resistance estimates.
"""

import argparse
import csv
import gzip
import itertools
import json
import tempfile
from dataclasses import dataclass
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml
from check_d1_actuators import ROBOT_DIR, D1MaxActuators, bench_spec
from plotly.offline import get_plotlyjs
from scipy.interpolate import interp1d
from scipy.ndimage import gaussian_filter1d

from rl_locomotion.recordings import MAX_INTERVAL_NS, read_recording

ROOT = Path(__file__).resolve().parents[2]
RESULTS = ROOT / "results/rl_locomotion"
MODELS = ("free", "ground", "viscous", "coulomb")
TESTS = ("armature_x2", "delay_4ms")
PHASES = ("steady", "accelerating", "braking", "reversing", "stopped", "other")


@dataclass
class Trial:
    """One recording in the mapped joint coordinates.

    Attributes:
        name: Recording directory name.
        t: Matched ROS header times in seconds relative to the first pair.
        cmd: Targets in rad, rad/s and N m, shape (N, 3, 16).
        state: Encoders and reported effort, same shape and units as cmd.
        mode: Wheel gain label at each command.
        motion: Leg gain profile at each command.
        spans: Contiguous slices separated by gaps and excluded motion changes.
        unmatched: Number of unpaired messages omitted.
        excluded: Number of matched frames without usable gain labels.
        origin_ns: Header timestamp of the first paired joint sample in ns.
    """

    name: str
    t: np.ndarray
    cmd: np.ndarray
    state: np.ndarray
    mode: np.ndarray
    motion: np.ndarray
    spans: list[slice]
    unmatched: int
    excluded: int
    origin_ns: int


def load_trial(bag: Path, drives: D1MaxActuators, axes: dict) -> Trial:
    """Pair exact stamps and apply the same mapping to targets and feedback."""
    rec = read_recording(bag, drives)
    keep = np.flatnonzero(rec.usable)
    if not len(rec.pairs):
        raise ValueError(f"No usable adjacent samples in {bag}.")
    stamps = rec.stamps[keep]
    rows = [axes[name] for name in drives.hardware_names]
    for row, motor in zip(rows, drives.ctrl_ids, strict=True):
        if drives.model.joint(row["joint"]).id != drives.model.actuator(motor).trnid[0]:
            raise ValueError(f"Mapping disagrees with motor {motor}.")
    signs = np.array([row["sign"] for row in rows])
    offsets = np.array([row["offset_rad"] for row in rows])
    if not np.all(np.abs(signs) == 1) or not np.isfinite(offsets).all():
        raise ValueError("Invalid signs or offsets in joint mapping.")
    cmd = rec.cmd[keep] * signs
    state = rec.state[keep] * signs
    cmd[:, 0] += offsets
    state[:, 0] += offsets
    motion = rec.motion[keep]
    gaps = (np.diff(keep) != 1) | (np.diff(stamps) > MAX_INTERVAL_NS)
    cuts = np.r_[0, np.flatnonzero(gaps | (motion[1:] != motion[:-1])) + 1, len(stamps)]
    spans = [slice(int(a), int(b)) for a, b in itertools.pairwise(cuts)]
    return Trial(
        bag.parent.name,
        (stamps - rec.stamps[0]) * 1e-9,
        cmd,
        state,
        rec.wheel[keep],
        motion,
        spans,
        rec.unmatched,
        len(rec.stamps) - len(keep),
        int(rec.stamps[0]),
    )


def model_for(free: bool, armature_scale: float = 1.0) -> mj.MjModel:
    """Build either four isolated wheels or the original flat-ground scene in memory."""
    if free:
        spec = bench_spec()
        for key in list(spec.keys):
            spec.delete(key)
        for motor in list(spec.actuators):
            if not motor.name.endswith("_FOOT_MOTOR"):
                spec.delete(motor)
        for joint in list(spec.joints):
            if not joint.name.endswith("_FOOT_JOINT"):
                spec.delete(joint)
    else:
        spec = mj.MjSpec.from_file(str(ROBOT_DIR / "scene.xml"))
        for geom in list(spec.geoms):
            if geom.meshname and not (geom.conaffinity or geom.contype):
                spec.delete(geom)
        used = {geom.meshname for geom in spec.geoms}
        for mesh in list(spec.meshes):
            if mesh.name not in used:
                spec.delete(mesh)
    for joint in spec.joints:
        if joint.name.endswith("_FOOT_JOINT"):
            joint.armature *= armature_scale
    return spec.compile()


def rollout(
    model: mj.MjModel,
    drives: D1MaxActuators,
    time: np.ndarray,
    commands: np.ndarray,
    modes: np.ndarray,
    motion: str,
    initial: np.ndarray,
    *,
    base_state: np.ndarray | None = None,
) -> tuple[np.ndarray, float | None]:
    """Predict one continuous run using only initial encoders and the command stream.

    Hold each measured command from its header stamp until the next command.
    Integrate on the physics grid, then interpolate predictions to ROS times.
    No measured velocity after initialization is available inside this loop.
    With a floating base, optionally supply initial orientation (wxyz), world
    linear velocity and body angular velocity. In that case the four wheel
    rates are followed by gyro z, world x/y displacement and body forward speed.
    """
    data = mj.MjData(model)
    free = model.nv == 4
    wheels = drives.wheels
    ids = wheels if free else np.arange(16)
    motors = [model.actuator(drives.model.actuator(drives.ctrl_ids[i]).name) for i in ids]
    controls = np.array([motor.id for motor in motors])
    joints = np.array([motor.trnid[0] for motor in motors])
    qids, vids = model.jnt_qposadr[joints], model.jnt_dofadr[joints]
    data.qpos[qids], data.qvel[vids] = initial[0, ids], initial[1, ids]
    if base_state is not None:
        if free or base_state.shape != (10,) or not np.isfinite(base_state).all():
            raise ValueError("Expected a floating base and ten finite initial values.")
        data.qpos[3:7] = base_state[:4]
        data.qvel[:6] = base_state[4:]
    if not free:
        # Place the lowest tire on the floor at the requested initial attitude.
        data.qpos[2] = 1
        mj.mj_forward(model, data)
        cylinders = [
            model.geom(model.joint(joints[i]).name.replace("_JOINT", "_LINK_collision")).id
            for i in wheels
        ]
        tilt = np.abs(data.geom_xmat[cylinders, 8])
        radius, halfwidth = model.geom_size[cylinders, :2].T
        bottom = data.geom_xpos[cylinders, 2] - halfwidth * tilt - radius * np.sqrt(1 - tilt**2)
        data.qpos[2] -= bottom.min()
    drives.reset()
    dt = model.opt.timestep
    relative = time - time[0]
    grid = np.arange(int(np.ceil(relative[-1] / dt)) + 1) * dt
    index = np.searchsorted(relative, grid[:-1] + 1e-10, side="right") - 1
    position, velocity = np.zeros((2, 16))
    predicted = np.empty((len(grid), 4))
    predicted[0] = initial[1, wheels]
    if base_state is not None:
        base = np.empty((len(grid), 10))
        base[0] = np.r_[data.qvel[5], data.qpos[:2], data.qpos[3:7], data.qvel[:3]]
    min_height = None if free else float(data.qpos[2])
    for step, j in enumerate(index, 1):
        position[ids], velocity[ids] = data.qpos[qids], data.qvel[vids]
        target, speed, ff = commands[j]
        torque = drives.step(
            position,
            velocity,
            target,
            speed,
            dt,
            wheel_mode=modes[j],
            motion=motion,
            feedforward=ff,
        )
        data.ctrl[controls] = torque[ids]
        mj.mj_step(model, data)
        predicted[step] = data.qvel[vids] if free else data.qvel[vids[wheels]]
        if base_state is not None:
            base[step, 0] = data.qvel[5]
            base[step, 1:3] = data.qpos[:2]
            base[step, 3:7] = data.qpos[3:7]
            base[step, 7:] = data.qvel[:3]
        if not free:
            min_height = min(min_height, float(data.qpos[2]))
    if base_state is not None:
        from scipy.spatial.transform import Rotation

        rotation = Rotation.from_quat(base[:, 3:7], scalar_first=True)
        forward = rotation.inv().apply(base[:, 7:])[:, 0]
        predicted = np.column_stack((predicted, base[:, 0], base[:, 1:3] - base[0, 1:3], forward))
    if data.warning.number.any() or not np.isfinite(predicted).all():
        raise RuntimeError("Unstable MuJoCo run.")
    return interp1d(grid, predicted, axis=0)(relative), min_height


def simulate(
    trial: Trial,
    drives: D1MaxActuators,
    free: mj.MjModel,
    fit: dict,
    heavy: D1MaxActuators,
    delayed: D1MaxActuators,
) -> tuple[dict, dict]:
    """Run all models with the same command history and restore passive parameters."""
    model = drives.model
    dofs = drives.dof_ids[drives.wheels]
    damping = model.dof_damping[dofs].copy()
    friction = model.dof_frictionloss[dofs].copy()
    curves, minimum = {}, {}
    try:
        for name in MODELS + TESTS:
            model.dof_damping[dofs] = damping
            model.dof_frictionloss[dofs] = friction
            if name == "viscous":
                model.dof_damping[dofs] = fit["viscous_Nm_s_rad"]
            if name == "coulomb":
                model.dof_frictionloss[dofs] = fit["coulomb_Nm"]
            bank = {"armature_x2": heavy, "delay_4ms": delayed}.get(name, drives)
            rig = free if name == "free" else bank.model
            values = np.empty((len(trial.t), 4))
            heights = []
            for span in trial.spans:
                init = trial.state[span.start, :2]
                if span.stop == span.start + 1:
                    values[span] = init[1, drives.wheels]
                    continue
                values[span], height = rollout(
                    rig,
                    bank,
                    trial.t[span],
                    trial.cmd[span],
                    trial.mode[span],
                    trial.motion[span.start],
                    init,
                )
                if height is not None:
                    heights.append(height)
            curves[name] = values
            minimum[name] = min(heights) if heights else None
            print(
                f"Predicted {trial.name} / {name}, minimum base height (m) = {minimum[name]}",
                flush=True,
            )
    finally:
        model.dof_damping[dofs] = damping
        model.dof_frictionloss[dofs] = friction
    return curves, minimum


def runs(labels: np.ndarray):
    """Yield constant runs as half-open index pairs and their common label."""
    cuts = np.r_[0, np.flatnonzero(labels[:-1] != labels[1:]) + 1, len(labels)]
    for start, end in itertools.pairwise(cuts):
        yield int(start), int(end), labels[start]


def smooth(t: np.ndarray, v: np.ndarray, sigma: float) -> tuple[np.ndarray, np.ndarray]:
    """Smooth a contiguous velocity trace on a uniform grid for segmentation only."""
    n = len(t)
    if n < 3:
        return v, np.zeros_like(v)
    grid = np.linspace(t[0], t[-1], n)
    sampled = interp1d(t, v, axis=0)(grid)
    speed = gaussian_filter1d(sampled, sigma / (grid[1] - grid[0]), axis=0, mode="nearest")
    accel = np.gradient(speed, grid, axis=0)
    return interp1d(grid, speed, axis=0)(t), interp1d(grid, accel, axis=0)(t)


def phases(t: np.ndarray, v: np.ndarray, a: np.ndarray) -> np.ndarray:
    """Label measured single-wheel motion by speed magnitude and signed crossings."""
    change = np.sign(v) * a
    labels = np.select(
        [abs(v) < 0.2, change > 0.6, change < -0.6],
        ["stopped", "accelerating", "braking"],
        default="steady",
    )
    # Require opposite speeds beyond a deadband. Stops followed by much later
    # travel in the opposite direction are two events rather than a reversal.
    confident = np.flatnonzero(abs(v) >= 0.35)
    for j in np.flatnonzero(np.diff(np.sign(v[confident]))):
        left, right = confident[j : j + 2]
        if t[right] - t[left] <= 0.5:
            start, end = np.searchsorted(t, [t[left] - 0.08, t[right] + 0.08])
            labels[start:end] = "reversing"
    for start, end, label in runs(labels):
        duration = t[end - 1] - t[start]
        if label == "reversing":
            continue
        if (
            duration < (0.35 if label == "steady" else 0.12)
            or label in ("accelerating", "braking")
            and abs(v[end - 1] - v[start]) < 0.20
        ):
            labels[start:end] = "other"
    return labels


def estimate(trial: Trial, drives: D1MaxActuators) -> dict:
    """Estimate two alternative lumped resistance terms from straight rolling.

    Average four nominal motor torques to cancel opposing wheel loads. Under
    quasi-steady translation, approximate that mean by b*w or b0*w+Fc*sign(w).
    Estimate one parameter at a time. No individual motor torque is observed.
    """
    wheels = drives.wheels
    damping = drives.model.dof_damping[drives.dof_ids[wheels]]
    if np.ptp(damping) > 1e-10:
        raise ValueError("The shared resistance fit expects equal nominal wheel damping.")
    kd = drives.wheel_modes["drive"]["kd"]
    speeds, efforts, windows = [], [], []
    for span in trial.spans:
        t = trial.t[span]
        raw = trial.state[span, 1][:, wheels]
        speed, accel = smooth(t, raw, 0.10)
        mean = speed.mean(axis=1)
        mask = (
            (trial.mode[span] == "drive")
            & (abs(mean) > 0.7)
            & (speed.std(axis=1) < 0.30)
            & (abs(accel.mean(axis=1)) < 0.50)
        )
        # The previous echo acts over the interval ending at this measurement.
        cmd = trial.cmd[span]
        tau = cmd[:-1, 2][:, wheels] + kd * (cmd[:-1, 1][:, wheels] - raw[1:])
        for start, end, active in runs(mask):
            if not active or t[end - 1] - t[start] < 0.4:
                continue
            speeds.extend(mean[start + 1 : end])
            efforts.extend(tau[start : end - 1].mean(axis=1))
            windows.append([float(t[start + 1]), float(t[end - 1])])
    if not speeds:
        raise ValueError("No sustained straight rolling in the calibration trial.")
    speed = np.asarray(speeds)
    effort = np.asarray(efforts)
    viscous = effort / speed
    coulomb = (effort - damping[0] * speed) * np.sign(speed)
    if np.median(viscous) <= 0 or np.median(coulomb) <= 0:
        raise ValueError("The observed load does not support positive resistance estimates.")
    return {
        "trial": trial.name,
        "windows_s": windows,
        "samples": len(speed),
        "speed_p05_p50_p95_rad_s": np.percentile(speed, [5, 50, 95]).tolist(),
        "mean_torque_p05_p50_p95_Nm": np.percentile(effort, [5, 50, 95]).tolist(),
        "baseline_Nm_s_rad": float(damping[0]),
        "viscous_Nm_s_rad": float(np.median(viscous)),
        "coulomb_Nm": float(np.median(coulomb)),
    }


def perturbations(model: mj.MjModel) -> tuple[D1MaxActuators, D1MaxActuators]:
    """Probe doubled wheel armature and 4 ms of extra wheel command delay separately."""
    heavy = D1MaxActuators(model_for(False, armature_scale=2.0))
    cfg = yaml.safe_load((ROBOT_DIR / "d1_max_actuators.yaml").read_text())
    lag = round(0.004 / model.opt.timestep)
    if not np.isclose(lag * model.opt.timestep, 0.004):
        raise ValueError("The delay probe requires a timestep dividing 4 ms.")
    cfg["wheel"]["delay_steps"] += lag
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "delay.yaml"
        path.write_text(yaml.safe_dump(cfg))
        delayed = D1MaxActuators(model, path)
    return heavy, delayed


def score(y: np.ndarray, curves: dict, mask: np.ndarray) -> dict:
    """Summarize prediction errors in rad/s on a common wheel-sample mask."""
    result = {"wheel_samples": int(mask.sum())}
    if not mask.any():
        return result
    for name, prediction in curves.items():
        error = prediction[mask] - y[mask]
        result[name] = {
            "rmse": float(np.sqrt(np.mean(error**2))),
            "mae": float(np.mean(abs(error))),
            "p95": float(np.percentile(abs(error), 95)),
            "bias": float(np.mean(error)),
        }
    return result


def evaluate(trial: Trial, drives: D1MaxActuators, curves: dict, heights: dict) -> tuple:
    """Extract per-wheel phases and compare raw measured velocities with each rollout."""
    wheels = drives.wheels
    names = [drives.hardware_names[i] for i in wheels]
    y = trial.state[:, 1, wheels]
    labels = np.full(y.shape, "initial", dtype="<U16")
    events = []
    for part, span in enumerate(trial.spans):
        time = trial.t[span]
        speed, accel = smooth(time, y[span], 0.075)
        for k, wheel in enumerate(names):
            phase = phases(time, speed[:, k], accel[:, k])
            phase[0] = "initial"
            labels[span, k] = phase
            for start, end, label in runs(phase):
                if label not in PHASES[:4]:
                    continue
                section = slice(span.start + start, span.start + end)
                row = {
                    "trial": trial.name,
                    "span": part,
                    "wheel": wheel,
                    "phase": str(label),
                    "start_s": float(time[start]),
                    "end_s": float(time[end - 1]),
                    "samples": end - start,
                    "start_rad_s": float(speed[start, k]),
                    "end_rad_s": float(speed[end - 1, k]),
                }
                for name, predicted in curves.items():
                    diff = predicted[section, k] - y[section, k]
                    row[name + "_rmse"] = float(np.sqrt(np.mean(diff**2)))
                events.append(row)
    valid = labels != "initial"
    scopes = {
        "all": valid,
        "drive": valid & (trial.mode[:, None] == "drive"),
        "hold": valid & (trial.mode[:, None] == "hold"),
    }
    for key in PHASES:
        scopes[key] = labels == key
    for i, name in enumerate(names):
        scopes[name] = valid & (np.arange(4) == i)
    ref = trial.cmd[:, 1, wheels]
    moving = valid & (abs(y) > 0.5) & (abs(ref) > 0.5)
    result = {
        "samples": len(trial.t),
        "unmatched": trial.unmatched,
        "excluded_gain_frames": trial.excluded,
        "reset_times_s": [float(trial.t[span.start]) for span in trial.spans],
        "duration_s": float(trial.t[-1]),
        "min_base_height_m": heights,
        "events": {p: sum(r["phase"] == p for r in events) for p in PHASES[:4]},
        "opposite_sign_fraction_above_0.5": float(np.mean(ref[moving] * y[moving] < 0))
        if moving.any()
        else None,
        "scores_rad_s": {s: score(y, curves, mask) for s, mask in scopes.items()},
        "rms_change_from_ground_rad_s": {
            name: float(np.sqrt(np.mean((curves[name][valid] - curves["ground"][valid]) ** 2)))
            for name in TESTS
        },
    }
    return labels, events, result


def save_traces(
    writer, trial: Trial, wheels: np.ndarray, names: list[str], labels: np.ndarray, curves: dict
) -> dict:
    """Write full-rate samples and return rounded copies for the offline figure."""
    display = {"time": trial.t.round(6).tolist(), "wheels": {}}
    for k, (j, name) in enumerate(zip(wheels, names, strict=True)):
        signals = {"target": trial.cmd[:, 1, j], "measured": trial.state[:, 1, j]}
        signals.update({key: values[:, k] for key, values in curves.items()})
        display["wheels"][name] = {
            key: values.round(4).tolist() for key, values in signals.items() if key not in TESTS
        }
        for part, span in enumerate(trial.spans):
            for i in range(span.start, span.stop):
                writer.writerow(
                    [
                        trial.name,
                        part,
                        trial.t[i],
                        name,
                        labels[i, k],
                        trial.mode[i],
                        trial.cmd[i, 2, j],
                        *(values[i] for values in signals.values()),
                    ]
                )
    return display


def main() -> None:
    """Fit on the first capture, freeze both alternatives and evaluate each trial."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture-root", type=Path, required=True, help="Parent of trial_*/bag.")
    parser.add_argument(
        "--mapping",
        type=Path,
        default=RESULTS / "d1_max_replay/joint_mapping.yaml",
        help="Candidate coordinates from replay_d1_motion.py.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=RESULTS / "d1_max_wheels",
        help="Destination for the report and data files.",
    )
    args = parser.parse_args()
    bags = sorted(args.capture_root.glob("trial_*/bag"))
    if len(bags) < 2:
        parser.error("Provide a calibration recording and at least one validation recording.")
    if args.output.exists() and any(args.output.iterdir()):
        parser.error("Choose a new --output directory to preserve existing results.")
    axes = yaml.safe_load(args.mapping.read_text())["axes"]
    drives = D1MaxActuators(model_for(False))
    heavy, delayed = perturbations(drives.model)
    free = model_for(True)
    names = [drives.hardware_names[i] for i in drives.wheels]
    trials = [load_trial(path, drives, axes) for path in bags]
    fit = estimate(trials[0], drives)
    print(f"Calibration on {fit['trial']}: {fit}", flush=True)
    summary = {
        "fit": fit,
        "wheel_order": names,
        "wheel_signs": [axes[n]["sign"] for n in names],
        "step_s": drives.model.opt.timestep,
        "trials": {},
        "protocol": [
            "All signals use the same offline candidate joint coordinates. Positive wheel speed is forward.",
            "ZOH at echo time. Previous measured samples are never fed back into the rollout.",
            "Reset after gaps above 7.5 ms, excluded samples or motion changes. Exclude reset samples.",
            "Initialize with measured angles and rates. Place the level base at rest on the lowest tire.",
            "Free wheels have a fixed base without contact. All other variants use the full flat scene.",
            "Ground uses nominal settings. Viscous replaces damping. Coulomb adds joint frictionloss.",
            "Each sensitivity probe changes only wheel armature or command delay from ground.",
            "Effective loads include contact and chassis effects. No electrical or intrinsic motor identification.",
            "Score raw wheel speeds. Events use 75 ms Gaussian smoothing and are counted per wheel.",
        ],
    }
    args.output.mkdir(parents=True, exist_ok=True)
    events, display = [], []
    with gzip.open(args.output / "traces.csv.gz", "wt", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "trial",
                "span",
                "time_s",
                "wheel",
                "phase",
                "mode",
                "ff_Nm",
                "target_rad_s",
                "measured_rad_s",
                *(key + "_rad_s" for key in MODELS + TESTS),
            ]
        )
        for trial in trials:
            curves, heights = simulate(trial, drives, free, fit, heavy, delayed)
            labels, segments, stats = evaluate(trial, drives, curves, heights)
            stats["role"] = "calibration" if trial is trials[0] else "validation"
            events.extend(segments)
            summary["trials"][trial.name] = stats
            display.append(save_traces(writer, trial, drives.wheels, names, labels, curves))
            print(
                trial.name,
                "RMSE (rad/s)",
                {
                    key: round(stats["scores_rad_s"]["all"][key]["rmse"], 4)
                    for key in MODELS + TESTS
                },
                flush=True,
            )
    with (args.output / "segments.csv").open("w", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(events[0]))
        writer.writeheader()
        writer.writerows(events)
    (args.output / "metrics.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    export_report(args.output / "report.html", summary, display, events)
    print(f"Exported results to {args.output}.")


def export_report(path: Path, summary: dict, display: list, events: list) -> None:
    """Embed Plotly, time series and per-wheel event selectors in a portable HTML file."""
    payload = json.dumps([summary, display, events], allow_nan=False, separators=(",", ":"))
    html = r"""<!doctype html>
<html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>D1 Max · 轮速独立预测</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#f2f5f8;color:#172735;font:15px/1.65 system-ui,sans-serif}
main{max-width:1180px;margin:auto;padding:22px}
header,.controls,.row{display:flex;align-items:center;gap:10px;flex-wrap:wrap}
header{justify-content:space-between}
h1{font-size:26px;margin:0}h2{font-size:17px;margin:0 0 8px}
p{margin:6px 0;color:#466078}b{color:#0c6e62}
section,.metric{background:white;border:1px solid #dde4eb;border-radius:12px;padding:16px}
section{margin:14px 0}.metric{flex:1;min-width:145px;padding:11px 16px}
.metric strong{font-size:25px;display:block;line-height:1.25}
.metric,table,select,button{font-variant-numeric:tabular-nums}
select,button{padding:7px 9px;font:inherit;color:inherit;border:1px solid #ccd7e1;background:white;border-radius:7px}
button,select{cursor:pointer}button:hover{background:#ecf8f5}
small{color:#577188;font-size:13px}
#chart{height:455px}
.scroll{overflow:auto}table{border-collapse:collapse;text-align:right;width:100%;white-space:nowrap}
th,td{padding:8px 12px;border-bottom:1px solid #e5ebf0}
td:first-child,th:first-child{text-align:left}
th{color:#526781;font-weight:500;background:#f5f8fa}
@media(max-width:650px){main{padding:10px}section{padding:10px}.metric{min-width:125px}h1{font-size:22px}#chart{height:415px}}
</style>
<main>
<header><h1>D1 Max · 轮速独立预测</h1><select id="trial" aria-label="录包"></select></header>
<p id="caption"></p>
<div id="scores" class="row"></div>
<section>
<div class="controls">
<select id="wheel" aria-label="车轮"></select>
<select id="action" aria-label="工况"></select>
<select id="event" aria-label="片段"></select>
<button id="prev">上一个</button><button id="next">下一个</button><button id="reset">全程</button>
</div>
<div id="chart"></div>
<small>上图对照指令与空载响应，下图对照实测与整机仿真。各轮正方向统一为前进。拖动可放大，双击恢复，点击图例可隐藏曲线。</small>
</section>
<section>
<h2>按工况对比 · 四轮汇总</h2>
<div class="scroll"><table><thead><tr><th>工况</th><th>单轮片段数</th><th>轮速样本数</th>
<th>空载</th><th>原整机</th><th>调整阻尼</th><th>增加干摩擦</th></tr></thead><tbody id="details"></tbody></table></div>
<p>表内误差为轮速 RMSE，单位 rad/s。每个轮子独立分段，片段数不能直接当成整机动作次数。全程还包括静止和短暂过渡。</p>
</section>
<section>
<h2>参数与适用范围</h2><p id="fit"></p><p id="sensitivity"></p>
<p>每个连续区间仅在起点读取实测关节角和速度。空载模型固定本体，关闭接触。整机模型使用平地和重力，起始机身水平、静止。之后每 2 ms 用最近的回显目标、前馈与仿真反馈计算力矩，原厂上层控制器没有在仿真中闭环运行。</p>
<p>两种拟合都包含轮地接触、车身负载及坐标误差的影响。当前数据不足以分别确定电机自身摩擦、惯量和驱动延迟。</p>
<details><summary>查看分段规则与录包信息</summary><p id="source"></p>
<p>只在分段时按 75 ms 标准差平滑实测轮速。低于 0.2 rad/s 归为静止。速度大小的变化率超过 ±0.6 rad/s² 时识别加减速，持续至少 0.12 s 且速度变化至少 0.2 rad/s。匀速要求至少 0.35 s。0.5 s 内跨越正负 0.35 rad/s 时优先标记换向，前后各扩展 0.08 s。误差使用原始实测轮速。</p>
<p>同时间戳配对。相邻配对间隔超过 7.5 ms 时，分段重置并跳过重置帧的评分。机身起始状态、实机到模型的坐标变换和驱动增益均有不确定性。</p>
</details></section></main>
<script>__PLOTLY__</script>
<script>
const [summary,records,events]=__PAYLOAD__;
const el=id=>document.getElementById(id), trials=Object.keys(summary.trials);
const select=el('trial'),wheel=el('wheel'),action=el('action'),eventMenu=el('event');
const names={all:'全程',accelerating:'加速',steady:'匀速',braking:'减速',reversing:'换向'};
const colors={measured:'#112738',target:'#986201',free:'#a9b5c1',ground:'#ce6046',viscous:'#7062b5',coulomb:'#008b78'};
const titles={measured:'实测',target:'目标',free:'空载',ground:'原整机',viscous:'调整阻尼',coulomb:'增加干摩擦'};
const methods=['free','ground','viscous','coulomb'];
const f=x=>x.toFixed(3);
trials.forEach((n,i)=>select.add(new Option((i?'验证':'估计')+' · '+summary.trials[n].duration_s.toFixed(1)+' 秒',i)));
select.selectedIndex=1;
const zh={fr4_foot:'右前',fl4_foot:'左前',br4_foot:'右后',bl4_foot:'左后'};
summary.wheel_order.forEach(n=>wheel.add(new Option(zh[n]+' · '+n,n)));
Object.keys(names).forEach(n=>action.add(new Option(names[n],n)));
const fit=summary.fit;
el('fit').textContent='仅用首段的 '+fit.windows_s.map(w=>w.map(x=>x.toFixed(2)).join('–')).join('、')+
' 秒估计。把四轮平均名义力矩视为准匀速阻力，分别计算力矩与平均轮速的比值，或扣除原阻尼力矩，取中位数。方案一将阻尼从 '+
fit.baseline_Nm_s_rad+' 调至 '+f(fit.viscous_Nm_s_rad)+' N·m·s/rad。方案二保留原阻尼，增加 '+f(fit.coulomb_Nm)+' N·m 的关节干摩擦。验证段沿用这两个值。';
let options=[];
function update(){
 const id=trials[+select.value],s=summary.trials[id],score=s.scores_rad_s;
 el('caption').textContent='全程四轮 RMSE（rad/s） · '+(s.role==='validation'?'参数冻结后验证':'阻力估计用录包')+' · '+s.samples.toLocaleString()+' 个配对时刻';
 el('scores').innerHTML=methods.map(k=>'<div class="metric">'+titles[k]+'<strong style="color:'+(k==='free'?'#576c7c':colors[k])+'">'+f(score.all[k].rmse)+'</strong></div>').join('');
 el('details').innerHTML=Object.entries(names).map(([p,label])=>{
   const a=score[p];
   return '<tr><td>'+label+'</td><td>'+(s.events[p]??'—')+'</td><td>'+a.wheel_samples.toLocaleString()+'</td>'+
   methods.map(k=>'<td>'+(a[k]?f(a[k].rmse):'—')+'</td>').join('')+'</tr>';
 }).join('');
 el('source').textContent=id+' · 未配对消息 '+s.unmatched+' 条 · 初始化时刻 '+s.reset_times_s.map(f).join('、')+' s';
 el('sensitivity').textContent='在原整机上分别改变一个参数。轮端附加惯量翻倍后 RMSE 为 '+f(score.all.armature_x2.rmse)+' rad/s，轮端指令额外延迟 4 ms 后为 '+f(score.all.delay_4ms.rmse)+' rad/s。两项仅用于敏感性检查。';
 options=events.filter(e=>e.trial===id&&e.wheel===wheel.value&&e.phase===action.value);
 eventMenu.replaceChildren();
 options.forEach((e,i)=>eventMenu.add(new Option((i+1)+' / '+options.length+' · '+e.start_s.toFixed(2)+'–'+e.end_s.toFixed(2)+' s',i)));
 if(!options.length) eventMenu.add(new Option(action.value==='all'?'全部时间':'无匹配片段 · 显示全程'));
 for(const id of ['event','prev','next'])el(id).disabled=!options.length;
 draw();
}
function draw(){
 const r=records[+select.value], e=options[eventMenu.selectedIndex], w=r.wheels[wheel.value];
 const range=e?[Math.max(0,e.start_s-0.65),Math.min(r.time.at(-1),e.end_s+0.65)]:[0,r.time.at(-1)];
 let a=r.time.findIndex(x=>x>=range[0]),b=r.time.findIndex(x=>x>range[1]);if(b<0)b=r.time.length;
 const data=['target','free','ground','viscous','coulomb','measured'].map((key,j)=>{
    const x=[],y=[];
    for(let i=a;i<b;i++){
      if(i>a&&r.time[i]-r.time[i-1]>0.0075){x.push(null);y.push(null)}
      x.push(r.time[i]);y.push(w[key][i]);
    }
    return {x,y,name:titles[key],type:'scatter',mode:'lines',yaxis:j<2?'y2':'y',
     line:{color:colors[key],width:j===5?1.65:1.45,dash:j===1?'dot':'solid'},
     hovertemplate:'%{y:.3f}<extra>'+titles[key]+'</extra>'}
 });
 const axis={gridcolor:'#e6edf2',zerolinecolor:'#a5b4c0',fixedrange:true};
 const shapes=e?[{type:'rect',xref:'x',yref:'paper',x0:e.start_s,x1:e.end_s,y0:0,y1:1,fillcolor:'#d3f3ec',opacity:.6,line:{width:0},layer:'below'}]:[];
 Plotly.react('chart',data,{
    font:{family:'system-ui,sans-serif',size:12,color:'#3c5066'},margin:{l:68,r:18,t:54,b:44},
    xaxis:{range,title:{text:'时间 (s)'},gridcolor:'#edf1f5',hoverformat:'.3f'},
    yaxis:{...axis,domain:[0,.60],title:{text:'轮速 (rad/s)'}},
    yaxis2:{...axis,domain:[.69,1],title:{text:'指令与空载'}},
    legend:{orientation:'h',y:1.03,yanchor:'bottom'},hovermode:'x unified',shapes
 },{responsive:true,displaylogo:false,displayModeBar:false});
}
[select,wheel,action].forEach(n=>n.onchange=update);
eventMenu.onchange=draw;
function move(d){eventMenu.selectedIndex=(eventMenu.selectedIndex+d+options.length)%options.length;draw()}
el('next').onclick=()=>move(1);el('prev').onclick=()=>move(-1);
el('reset').onclick=()=>{action.value='all';update()};
update();
</script></html>"""
    html = html.replace("__PAYLOAD__", payload.replace("<", r"\u003c"))
    path.write_text(html.replace("__PLOTLY__", get_plotlyjs()), encoding="utf-8")


if __name__ == "__main__":
    main()
