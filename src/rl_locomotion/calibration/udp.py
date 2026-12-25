"""Fit and validate isolated D1 Max Sim2Motor drives from saved UDP pulses."""

from contextlib import closing
from dataclasses import dataclass
import json
from pathlib import Path
import sqlite3

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.signal import lfilter
import yaml

from .. import ROBOT_DIR
from ..hardware.lowlevel import Frame, State
from ..simulation.actuators import D1MaxActuators
from ..simulation.scene import bench_spec

DT = 0.002
TRIALS = (
    "trial_20261223_072923_69c2590e",
    "trial_20261223_073419_e148a0ef",
    "trial_20261223_081349_da7bfc19",
    "trial_20261223_081857_a39076fa",
)
LOSSES = ("damping", "frictionloss", "armature")
FIELDS = ("position_rad", "velocity_rad_s", "effort_nm")


@dataclass
class Pulse:
    """One active command interval in model coordinates.

    Attributes:
        number: One-based pulse ID within this capture.
        index: Motor index in hardware order.
        rig: Independent model with the other hinges fixed at their starting pose.
        initial: Initial angle and speed in rad and rad/s.
        gains: Recorded position and velocity gains, constant during the pulse.
        commands: Held position, velocity and feedforward targets at 2 ms intervals.
        observed: Aligned angle, speed and reported effort, shape (N, 3).
        timing: Timestamped command and feedback matrices for delay identification.
        delta: Signed raw encoder peak in rad or rad/s.
        duration: Requested pulse duration in seconds.
    """

    number: int
    index: int
    rig: mj.MjModel
    initial: tuple
    gains: tuple
    commands: list
    observed: np.ndarray
    timing: tuple
    delta: float
    duration: float


def read_pulse(db, job, drives, axes):
    """Reconstruct the last pre-pulse pose and hold each actual command until replaced."""
    name, number = job["axis"], job["id"]
    index = drives.hardware_names.index(name)
    commands = np.array(db.execute(
        "SELECT f.t_ns,c.position,c.velocity,c.effort,c.kp,c.kd,f.release "
        "FROM frames f JOIN commands c ON c.frame_id=f.id "
        "WHERE f.jog_id=? AND c.axis=? ORDER BY f.t_ns", (number, name)
    ).fetchall(), dtype=float)
    if (job["phase"] != "finished" or job["fault"] or len(commands) != job["sent"]
            or len(commands) <= 3 or not np.all(commands[-3:, 6] == 1)
            or np.any(commands[:-3, 6]) or not np.isfinite(commands).all()):
        raise ValueError(f"Invalid command or release frames for {name} pulse {number}.")
    start, end = int(commands[0, 0]), int(commands[-3, 0])
    tx = commands[:-3]
    gains = (job["kp"], job["kd"])
    if not np.all(tx[:, 4:6] == gains):
        raise ValueError("This experiment requires constant gains during a pulse.")
    # Use only pre-command samples for tilt. The first three IMU fields are
    # interpreted as stationary specific force in base coordinates for these logs.
    packets = db.execute(
        "SELECT packet FROM frames WHERE device_stamp IS NOT NULL AND t_ns BETWEEN ? AND ? "
        "ORDER BY t_ns", (start - 150_000_000, start - 1)
    )
    states = [State.unpack(Frame.unpack(row[0]).payload) for row in packets]
    if not states:
        raise ValueError("Missing pre-pulse feedback.")
    acc = np.median([s.imu[:3] for s in states], axis=0)
    if not 9 < np.linalg.norm(acc) < 11:
        raise ValueError("Unrecognized stationary IMU data.")
    last = states[-1].axes
    angles = [axes[n]["sign"] * last[n].position + axes[n]["offset_rad"]
              for n in drives.hardware_names]
    sign, zero = axes[name]["sign"], axes[name]["offset_rad"]
    rig = drives.single_axis_model(index, angles, gravity=-9.81 * acc / np.linalg.norm(acc))
    if name in drives.udp_position_limits:
        rig.jnt_range[0] = sorted(sign * x + zero for x in drives.udp_position_limits[name])
    initial = (sign * job["origin_rad"] + zero, sign * last[name].velocity)
    feedback = np.array(db.execute(
        "SELECT f.t_ns,s.position,s.velocity,s.effort FROM frames f JOIN states s "
        "ON s.frame_id=f.id WHERE s.axis=? AND f.t_ns BETWEEN ? AND ? ORDER BY f.t_ns",
        (name, start - 20_000_000, end + 20_000_000)
    ).fetchall(), dtype=float)
    if (not len(feedback) or not np.isfinite(feedback).all()
            or feedback[0, 0] > start or feedback[-1, 0] < end):
        raise ValueError("Incomplete feedback coverage.")
    if index in drives.wheels:
        feedback[:, 1] = np.unwrap(feedback[:, 1])
        feedback[:, 1] += 2 * np.pi * round((job["origin_rad"] - feedback[0, 1]) / (2 * np.pi))
    times = np.arange(start, end, round(DT * 1e9))
    active = feedback[(feedback[:, 0] >= start) & (feedback[:, 0] < end)]
    timing = (tx, active)
    held = tx[np.searchsorted(tx[:, 0], times, side="right") - 1, 1:4]
    observed = np.column_stack([np.interp(times, feedback[:, 0], col) for col in feedback[:, 1:].T])
    transform = np.array([zero, 0.0, 0.0])
    return Pulse(number, index, rig, initial, gains, (sign * held + transform).tolist(),
                 sign * observed + transform, timing, job["delta"], job["duration_s"])


def load_trial(path, drives, axes):
    """Require the planned six complete pulses for a single axis in a sealed trial."""
    with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)) as db:
        db.row_factory = sqlite3.Row
        db.execute("PRAGMA query_only = ON")
        trial = db.execute("SELECT * FROM trial").fetchone()
        jobs = db.execute("SELECT * FROM jogs ORDER BY id").fetchall()
        if (trial["outcome"] != "manual_stop" or trial["rejected"]
                or [j["id"] for j in jobs] != list(range(1, 7))
                or len({j["axis"] for j in jobs}) != 1):
            raise ValueError(f"Unexpected trial structure in {path.name}.")
        return [read_pulse(db, job, drives, axes) for job in jobs]


def effort_error(pulses, steps, response):
    """Score effective delay against reported effort using measured states only here."""
    errors = []
    for pulse in pulses:
        tx, obs = pulse.timing
        k = np.searchsorted(tx[:, 0], obs[:, 0] - steps * DT * 1e9, side="right") - 1
        q, v, ff, kp, kd = tx[np.maximum(k, 0), 1:6].T
        pred = kp * (q - obs[:, 1]) + kd * (v - obs[:, 2]) + ff
        if response:
            decay = np.exp(-DT / response)
            pred = lfilter([1 - decay], [1, -decay], pred)
        errors.append(pred - obs[:, 3])
    return float(np.sqrt(np.mean(np.concatenate(errors) ** 2)))


def simulate(pulse, drives, parameters):
    """Roll out an entire pulse from one initial state with no feedback resets."""
    m = pulse.rig
    motor = drives.suspended_motor(m, pulse.index, *pulse.gains, parameters=parameters)
    data = mj.MjData(m)
    data.qpos[0], data.qvel[0] = pulse.initial
    result = np.empty_like(pulse.observed)
    for i, target in enumerate(pulse.commands):
        q, v = float(data.qpos[0]), float(data.qvel[0])
        effort = motor.step(target, q, v, DT)["effort"]
        result[i] = q, v, effort
        data.qfrc_applied[0] = effort
        mj.mj_step(m, data)
    if np.any(data.warning.number) or not np.isfinite(result).all():
        raise ValueError("Unstable simulated pulse.")
    return result

def baseline(pulse):
    """Read the original MJCF losses before fitting mutates the isolated rig."""
    m = pulse.rig
    return dict(damping=float(m.dof_damping[0]), frictionloss=float(m.dof_frictionloss[0]),
                armature=float(m.dof_armature[0]), delay_steps=0, response_time=0.0)


def fit(train, drives, base):
    """Estimate effective controller timing, then fit joint losses on full rollouts."""
    grid = [(effort_error(train, lag, tau), lag, tau)
            for lag in range(9) for tau in (0.0, 0.002, 0.004, 0.008, 0.016)]
    _, lag, tau = min(grid)
    wheel = train[0].index in drives.wheels
    params = dict(base, delay_steps=lag, response_time=tau)

    def residual(values):
        """Measure wheel speed or joint angle with a 40 ms velocity weight."""
        candidate = dict(params, **dict(zip(LOSSES, values, strict=True)))
        errors = np.vstack([simulate(p, drives, candidate) - p.observed for p in train])
        return errors[:, 1] if wheel else np.r_[errors[:, 0], 0.04 * errors[:, 1]]

    start = [base["damping"], 0.2 if wheel else 1.0, base["armature"]]
    maximum = [0.2, 0.7, 0.05] if wheel else [4.0, 4.0, 0.15]
    solution = least_squares(residual, start, bounds=(0, maximum), diff_step=0.003,
                             ftol=2e-5, xtol=2e-5, max_nfev=40)
    if not solution.success:
        raise RuntimeError(solution.message)
    params.update(zip(LOSSES, [round(float(x), 7) for x in solution.x], strict=True))
    return params, grid


def rmse(error):
    """Summarize the three error channels in native units."""
    return dict(zip(FIELDS, np.sqrt(np.mean(error**2, axis=0)).tolist(), strict=True))


def evaluate(pulses, drives, base, tuned):
    """Measure rollout errors separately for each pulse and each split."""
    report, curves = {}, []
    for split, group in (("fit", pulses[:4]), ("validation", pulses[4:])):
        original, calibrated, rows = [], [], []
        for p in group:
            old = simulate(p, drives, base)
            new = simulate(p, drives, tuned)
            original.append(old - p.observed)
            calibrated.append(new - p.observed)
            rows.append(dict(jog=p.number, delta=p.delta, duration_s=p.duration, gains=p.gains,
                             ticks=len(old), gravity=p.rig.opt.gravity.tolist(),
                             before=rmse(original[-1]), after=rmse(calibrated[-1])))
            if split == "validation":
                curves.append((p, old, new))
        report[split] = dict(before=rmse(np.vstack(original)), after=rmse(np.vstack(calibrated)),
                             pulses=rows)
    return report, curves


def write_plot(path, curves, axes):
    """Plot both held-out pulses per axis in raw encoder coordinates."""
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots

    labels = {"fl4_foot": "轮毂", "fl3_knee_pitch": "膝俯仰",
              "fl2_hip_pitch": "髋俯仰", "fl1_hip_roll": "髋外展"}
    titles = [f"{labels[name]}　#{p.number}　{p.delta:+g} "
              f"{'rad/s' if name.endswith('foot') else 'rad'} · {p.duration:g} s"
              for name, group in curves.items() for p, _, _ in group]
    fig = make_subplots(rows=4, cols=2, subplot_titles=titles,
                        horizontal_spacing=0.085, vertical_spacing=0.083)
    colors = ("#64748b", "#192534", "#d87825", "#087f8c")
    modes = ("关节偏移与轮速", "角速度", "力矩与上报 effort")
    visibility, layouts = [], []
    for mode in range(len(modes)):
        layout = {}
        for row, (name, group) in enumerate(curves.items(), 1):
            field = 1 if mode == 0 and name.endswith("foot") else mode
            unit = ("rad", "rad/s", "N·m")[field]
            sign = axes[name]["sign"]
            for col, (p, old, new) in enumerate(group, 1):
                yaxis = 2 * row + col - 2
                key = "yaxis" if yaxis == 1 else f"yaxis{yaxis}"
                layout[key + ".title.text"] = unit
                layout[key + ".autorange"] = True
                t = np.arange(0, len(new), 2) * DT
                offset = p.initial[0] if field == 0 else 0.0
                series = (np.asarray(p.commands), p.observed, old, new)
                for i, (data, title) in enumerate(zip(series, ("指令", "实测", "原模型", "标定模型"))):
                    # A PD joint has zero velocity and feedforward targets. The
                    # plotted torque is controller output, not feedforward.
                    if i == 0 and mode != 0:
                        continue
                    y = sign * (data[::2, field] - offset)
                    fig.add_trace(go.Scatter(
                        x=t, y=y, mode="lines", name=title, legendgroup=title,
                        line=dict(width=1.6, color=colors[i], dash="dot" if not i else "solid"),
                        visible=mode == 0, showlegend=yaxis == 1,
                        hovertemplate="%{y:.4f} " + unit + "<extra>%{fullData.name}</extra>",
                    ), row=row, col=col)
                    visibility.append(mode)
                if not mode:
                    fig.update_yaxes(title_text=unit, row=row, col=col)
        layouts.append(layout)
    buttons = [dict(method="update", label=m,
                    args=[dict(visible=[v == i for v in visibility]), layouts[i]])
               for i, m in enumerate(modes)]
    fig.update_xaxes(title_text="时间（s）", row=4)
    fig.update_layout(
        title=dict(text="D1 Max　左前单轴标定 · 留出动作 5 和 6", x=0.04, y=0.98),
        updatemenus=[dict(type="buttons", buttons=buttons, x=0, xanchor="left", y=1.045,
                          yanchor="bottom", direction="right")],
        legend=dict(orientation="h", x=1, xanchor="right", y=1.05, yanchor="bottom"),
        hovermode="x unified", template="plotly_white", height=1280,
        margin=dict(t=170, l=72, r=32, b=70), font=dict(family="sans-serif"),
    )
    fig.write_html(path, include_plotlyjs=True, config=dict(displaylogo=False))


def fit_pulses(capture: Path, output: Path, *, verify: bool) -> None:
    """Fit the December four-axis trial set, or verify the saved calibration."""
    axes = yaml.safe_load((ROBOT_DIR / "d1_max_display_mapping.yaml").read_text())["axes"]
    drives = D1MaxActuators(bench_spec().compile())
    report, curves = {}, {}
    for trial in TRIALS:
        pulses = load_trial(capture / (trial + ".sqlite3"), drives, axes)
        index = pulses[0].index
        name = drives.hardware_names[index]
        base = baseline(pulses[0])
        if verify:
            candidate, grid = drives.suspended[name], None
        else:
            candidate, grid = fit(pulses[:4], drives, base)
        results, curves[name] = evaluate(pulses, drives, base, candidate)
        report[name] = dict(trial=trial, original=base, suspended=candidate,
                            timing_grid_rmse_steps_seconds=grid, **results)
        if not verify:
            # These two additional folds are diagnostics only. Never use their
            # estimates to update the candidate tested on longer pulses.
            checks = []
            for i in (0, 2):
                fold = pulses[:i] + pulses[i + 2:] + pulses[i:i + 2]
                other, _ = fit(fold[:4], drives, base)
                scores, _ = evaluate(fold, drives, base, other)
                checks.append(dict(parameters=other, **scores["validation"]))
            report[name]["alternate_splits"] = checks
        print(name, candidate, flush=True)
        for split, score in results.items():
            print(split, "RMSE [rad, rad/s, N m]", np.round(list(score["before"].values()), 6),
                  "->", np.round(list(score["after"].values()), 6), flush=True)
    output.mkdir(parents=True, exist_ok=False)
    (output / "metrics.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    write_plot(output / "validation.html", curves, axes)
    print("Saved", output)
