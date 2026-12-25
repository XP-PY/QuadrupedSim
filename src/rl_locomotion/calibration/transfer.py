"""Replay frozen D1 Max motor profiles on identical floating-base ground windows."""

from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np
import yaml

from .. import ROBOT_DIR
from ..simulation.actuators import BODY_PROFILES, D1MaxActuators
from .ground import TEST_TURNS, TRIALS, Run, clips, load_runs, metrics, predict
from .wheel_analysis import model_for, rollout

# Use the same test segments as the flat-ground calibration. No fitting here.
CASES = {
    "turns_sport": ("mixed", TEST_TURNS[:2]),
    "turns_crawl": ("mixed", TEST_TURNS[2:3]),
    "turns_knee_same": ("mixed", TEST_TURNS[3:]),
    "reverse_crawl": ("mixed", [(270.55, 274.6)]),
    "straight_knee_same": ("mixed", [(352.5, 370.0)]),
    "132624": ("132624", None),
    "145034": ("145034", None),
}
RUNS: dict[str, Run] = {}


def initialize(runs: dict[str, Run]) -> None:
    """Share immutable recordings across worker tasks."""
    global RUNS
    RUNS = runs


def simulate(task: tuple) -> list:
    """Roll out 16 axes without any measured state corrections after each start."""
    profile, key, windows = task
    run = RUNS[key]
    trial = run.trial
    drives = D1MaxActuators(model_for(False), profile=profile)
    return [rollout(drives.model, drives, trial.t[s], trial.cmd[s], trial.mode[s],
                    trial.motion[s.start], trial.state[s.start, :2],
                    base_state=run.initial[s.start], include_legs=True) for s in windows]


def rms(errors: np.ndarray) -> float:
    """Pool equal-weight squared errors across the supplied samples and axes."""
    return float(np.sqrt(np.mean(np.square(errors))))


def score(run: Run, windows: list, predictions: list, legs: np.ndarray) -> dict:
    """Add joint tracking to the ground benchmark, excluding the reset samples."""
    values, heights = zip(*predictions)
    scores = metrics(run, windows, values)
    pred = np.vstack([v[1:, 8:] for v in values])
    ref = np.concatenate([run.trial.state[s.start + 1:s.stop, :2] for s in windows])
    errors = pred.reshape(-1, 2, len(legs)) - ref[:, :, legs]
    scores.update(
        leg_position_rmse=rms(errors[:, 0]),
        leg_velocity_rmse=rms(errors[:, 1]),
        min_base_height_m=min(heights),
        position_by_axis=np.sqrt(np.mean(errors[:, 0] ** 2, axis=0)).tolist(),
        velocity_by_axis=np.sqrt(np.mean(errors[:, 1] ** 2, axis=0)).tolist(),
    )
    return scores


def continuous(profile: str, config: Path = ROBOT_DIR / "d1_max_actuators.yaml") -> dict:
    """Check turn and reverse without a reset inside the historical crawl span."""
    tr = RUNS["mixed"].trial
    s = next(s for s in tr.spans if tr.t[s.start] <= 259.25 and tr.t[s.stop - 1] >= 274.6)
    if tr.motion[s.start] != "crawl":
        raise ValueError("Expected a continuous crawl span.")
    drives = D1MaxActuators(model_for(False), config, profile=profile)
    t = tr.t[s]
    # Match the historical test's level base at rest, including its initial time.
    values, height = rollout(drives.model, drives, t, tr.cmd[s], tr.mode[s], "crawl",
                             tr.state[s.start, :2], include_legs=True)
    result = dict(initial_time_s=float(t[0]), end_time_s=float(t[-1]), min_base_height_m=height)
    for label, (start, end) in (("turn", TEST_TURNS[2]), ("reverse", CASES["reverse_crawl"][1][0])):
        mask = (t >= start) & (t < end)
        result[label + "_wheel_rmse"] = rms(values[mask, :4] - tr.state[s, 1][mask][:, drives.wheels])
        result[label + "_leg_rmse"] = rms(values[mask, 4:16] - tr.state[s, 0][mask][:, drives.legs])
    return result


def crawl_ablation(mask: int) -> tuple[str, dict]:
    """Isolate the three transferred leg effects with the same grounded wheels."""
    cfg = yaml.safe_load((ROBOT_DIR / "d1_max_actuators.yaml").read_text(encoding="utf-8"))
    model = model_for(False)
    run = RUNS["mixed"]
    windows = clips(run, CASES["turns_crawl"][1])
    for stem, name, group in cfg["axes"]:
        if group == "wheel" or name not in cfg["suspended"]:
            continue
        params = cfg["suspended"][name]
        dof = model.joint(stem + "_JOINT").dofadr[0]
        if not mask & 1:
            params.update(damping=float(model.dof_damping[dof]),
                          frictionloss=float(model.dof_frictionloss[dof]))
        if not mask & 2:
            params["armature"] = float(model.dof_armature[dof])
        if not mask & 4:
            params.update(delay_steps=cfg["leg"]["delay_steps"],
                          response_time=cfg["leg"]["response_time"])
    with TemporaryDirectory() as tmp:
        config = Path(tmp) / "candidate.yaml"
        config.write_text(yaml.safe_dump(cfg), encoding="utf-8")
        drives = D1MaxActuators(model, config, profile="legs")
        row = metrics(run, windows, [predict(drives, run, w) for w in windows])
        long_run = continuous("legs", config)
    keys = ("loss", "inertia", "timing")
    label = "+".join(k for i, k in enumerate(keys) if mask & (1 << i)) or "none"
    return label, dict(wheel_rmse=row["wheel_rmse"], gyro_rmse=row["gyro_rmse"],
                       continuous_wheel_rmse=long_run["turn_wheel_rmse"])


def plot_transfer(report: dict, path: Path) -> None:
    """Compare relative errors to flat_ground with absolute values on hover."""
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots

    dates = {"132624": "12 月 16 日", "145034": "12 月 18 日"}
    titles = [f"{date} · {report['scores'][key]['flat_ground']['windows']} 个窗口"
              for key, date in dates.items()]
    fig = make_subplots(rows=3, cols=1, vertical_spacing=0.125, row_heights=[5, 5, 2.6],
                        subplot_titles=titles + ["仅迁移腿部 · 各关节位置误差变化（rad）"])
    fields = ["leg_position_rmse", "leg_velocity_rmse", "wheel_rmse", "gyro_rmse",
              "forward_rmse", "xy_end_rmse"]
    units = ["腿角 rad", "腿速 rad/s", "轮速 rad/s", "转向 rad/s", "前向 m/s", "位移 m"]
    models = ["original", "full", "wheels", "hybrid", "legs"]
    axis_before, axis_after = [], []

    def heatmap(row, x, y, before, after):
        """Show percentage reduction and keep the signs of larger regressions."""
        diff = 100 * (1 - after / before)
        fig.add_trace(go.Heatmap(
            x=x, y=y, z=diff, zmin=-50, zmax=50, xgap=3, ygap=3, showscale=False,
            colorscale=[[0, "#902f27"], [0.5, "#f6f8fa"], [1, "#00615e"]],
            customdata=np.stack((before, after), axis=-1),
            text=[[f"{value:+.1f}%" for value in line] for line in diff], texttemplate="%{text}",
            hovertemplate=("%{y} · %{x}<br>平地标定 %{customdata[0]:.5f}"
                           "<br>对照模型 %{customdata[1]:.5f}<br>误差降幅 %{text}<extra></extra>"),
        ), row=row, col=1)

    for row, key in enumerate(dates, 1):
        scores = report["scores"][key]
        base = scores["flat_ground"]
        a = np.array([[scores[name][field] for field in fields] for name in models])
        b = np.broadcast_to([base[field] for field in fields], a.shape)
        heatmap(row, units, models, b, a)
        axis_before.append(base["position_by_axis"])
        axis_after.append(scores["legs"]["position_by_axis"])
    heatmap(3, [name[:3].upper() for name in report["leg_order"]], list(dates.values()),
            np.array(axis_before), np.array(axis_after))
    fig.update_yaxes(autorange="reversed", row=3, col=1)
    fig.update_layout(template="plotly_white", height=970, margin=dict(l=110, r=35, t=115, b=70),
                      title=dict(x=0.06, y=0.97, text="D1 Max　整机迁移验证<br>"
                                 "<sup>相对平地标定的 RMSE 降幅　绿色为误差下降，红色为误差上升。"
                                 "悬停查看原值，色深在 ±50% 处饱和。</sup>"))
    fig.write_html(path, include_plotlyjs=True, config=dict(displaylogo=False))


def evaluate_transfer(archive: Path, mapping: Path, output: Path, *, jobs: int) -> None:
    """Score all fixed profiles on the same windows and save a new JSON report."""
    chart = output.with_suffix(".html")
    names = {key: TRIALS[key] for key in ("mixed", "132624", "145034")}
    runs = load_runs(archive, mapping, names, jobs)
    bank = D1MaxActuators(model_for(False))
    report = dict(trials=names, cases=CASES, mujoco_version=mj.__version__,
                  timestep_s=bank.model.opt.timestep, suspended=bank.suspended,
                  flat_ground=yaml.safe_load((ROBOT_DIR / "d1_max_actuators.yaml").read_text(
                      encoding="utf-8"))["flat_ground"],
                  leg_order=[bank.hardware_names[i] for i in bank.legs],
                  units=dict(leg_position_rmse="rad", leg_velocity_rmse="rad/s",
                             wheel_rmse="rad/s", gyro_rmse="rad/s", forward_rmse="m/s",
                             xy_end_rmse="m"), scores={})
    with ProcessPoolExecutor(max_workers=jobs, initializer=initialize, initargs=(runs,)) as pool:
        for case, (key, intervals) in CASES.items():
            windows = clips(runs[key], intervals)
            batches = [windows[i:i + 10] for i in range(0, len(windows), 10)]
            tasks = [(profile, key, batch) for profile in BODY_PROFILES for batch in batches]
            answers = pool.map(simulate, tasks)
            scores = {}
            for profile in BODY_PROFILES:
                predictions = [p for _ in batches for p in next(answers)]
                scores[profile] = score(runs[key], windows, predictions, bank.legs)
                row = scores[profile]
                print(case, profile, "leg/wheel/gyro RMSE", *(round(row[k], 5) for k in
                      ("leg_position_rmse", "wheel_rmse", "gyro_rmse")), flush=True)
            report["scores"][case] = scores
        report["continuous_crawl"] = dict(zip(BODY_PROFILES, pool.map(continuous, BODY_PROFILES),
                                               strict=True))
        report["crawl_turn_ablation"] = dict(pool.map(crawl_ablation, range(8)))
    output.parent.mkdir(exist_ok=True, parents=True)
    with output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    plot_transfer(report, chart)
    print("Saved", output, chart)
