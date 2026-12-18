"""Fit D1 Max wheel resistance and test dynamic and contact parameters offline.

The short and mixed runs provide calibration data. Validation bags are
scored only after all candidates have been selected. No model files are edited.
"""

import argparse
import itertools
import json
import tempfile
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml
from analyze_d1_wheels import (
    RESULTS,
    Trial,
    estimate,
    load_trial,
    model_for,
    phases,
    rollout,
    smooth,
)
from check_d1_actuators import ROBOT_DIR, D1MaxActuators
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore
from scipy.interpolate import interp1d
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

IMU = "/imu_shm_publisher/imu_central"
ODOM = "/odom/mc_odom"
SLAM = "/kiss_slam/odometry"
# Seconds from the first matched joint header in the 2026-12-18 mixed run.
# Each interval stays within one motion, excluding transitions and data gaps.
TRANSIENT = [
    (18.4, 20.4),
    (36, 38),
    (44, 46),
    (53.8, 55.8),
    (61.2, 63.2),
    (66, 68),
    (69.6, 71.6),
    (83.8, 85.8),
    (92, 94),
    (105.8, 107.8),
    (112.8, 114.8),
    (139.4, 141.4),
    (142, 144),
    (148, 151),
    (154, 157.5),
]
TURNS = [(171, 177), (179, 183), (250, 258), (381, 389)]
TEST_TURNS = [(187, 195), (198, 204), (259.25, 269.5), (390, 398)]
WHEELS = np.arange(3, 16, 4)


@dataclass(frozen=True)
class Parameters:
    """Constant settings shared by four D1 Max wheels in a flat scene.

    Attributes:
        damping: Wheel damping in N m s/rad.
        dry: Equivalent dry resistance per wheel in N m.
        armature: Reflected wheel inertia in kg m^2.
        delay: Additional Sim2Motor wheel delay in physics steps.
        sliding: Sliding friction coefficient.
        torsion: Torsional contact friction length in m.
        rolling: Rolling contact friction length in m.
    """

    damping: float = 0.05
    dry: float = 0.0
    armature: float = 0.002
    delay: int = 0
    sliding: float = 0.8
    torsion: float = 0.005
    rolling: float = 0.0001


@dataclass
class Run:
    """Telemetry synchronized with the retained joint samples.

    Attributes:
        trial: Mapped joint data and spans.
        initial: Initial quaternion, linear and angular velocities per sample.
        gyro: Measured body z angular rate in rad/s.
        laser: Optional KISS-SLAM x, y, yaw and forward speed in SI units.
        phase: Measured per-wheel phase for scoring each motion separately.
    """

    trial: Trial
    initial: np.ndarray
    gyro: np.ndarray
    laser: np.ndarray | None
    phase: np.ndarray


def sensors(bag: Path, origin_ns: int) -> tuple[dict, str]:
    """Read independent gyro and optional SLAM alongside controller odometry."""
    streams = {IMU: [], ODOM: [], SLAM: []}
    store = get_typestore(Stores.ROS2_HUMBLE)
    frame = ""
    with Reader(bag) as reader:
        connections = [c for c in reader.connections if c.topic in streams]
        for c, _, raw in reader.messages(connections=connections):
            msg = store.deserialize_cdr(raw, c.msgtype)
            stamp = msg.header.stamp
            t = (stamp.sec * 10**9 + stamp.nanosec - origin_ns) * 1e-9
            if c.topic == IMU:
                w = msg.angular_velocity
                row = [w.x, w.y, w.z]
            else:
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                v = msg.twist.twist.linear
                row = [p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z]
                if c.topic == SLAM:
                    if frame and frame != msg.child_frame_id:
                        raise ValueError("SLAM child frame changed.")
                    frame = msg.child_frame_id
            streams[c.topic].append([t, *row])
    for name, rows in streams.items():
        if not rows and name == SLAM:
            continue
        if (
            len(rows) < 3
            or not np.isfinite(rows).all()
            or np.any(np.diff(np.asarray(rows)[:, 0]) <= 0)
        ):
            raise ValueError(f"Missing or invalid {name} timestamps or values in {bag}.")
    return {k: np.asarray(v) for k, v in streams.items()}, frame


def sample(stream: np.ndarray, values: np.ndarray, t: np.ndarray, gap: float) -> np.ndarray:
    """Interpolate on header times, leaving missing data and long gaps invalid."""
    times = stream[:, 0]
    x = interp1d(times, values, axis=0, bounds_error=False, fill_value=np.nan)(t)
    j = np.clip(np.searchsorted(times, t), 1, len(times) - 1)
    x[times[j] - times[j - 1] > gap] = np.nan
    return x


def laser_reference(a: np.ndarray, frame: str, t: np.ndarray) -> np.ndarray:
    """Convert the two recorder conventions to planar base motion at scan midpoint."""
    a = a.copy()
    a[:, 0] += 0.05
    rot = Rotation.from_quat(a[:, 4:8])
    center = a[:, 1:4]
    if frame == "rslidar_head":
        mount = Rotation.from_euler("y", np.pi / 2)
        rot = mount * rot * mount.inv()
        center = mount.apply(center) - rot.apply([0.4043, 0, -0.0377])
    elif frame != "base_link":
        raise ValueError(f"Unsupported SLAM frame: {frame}")
    yaw = np.unwrap(rot.as_euler("xyz")[:, 2])
    # The runs have 10 Hz scans, occasionally with missing frames.
    pos = gaussian_filter1d(center[:, :2], 1.0, axis=0)
    vel = np.gradient(pos, a[:, 0], axis=0)
    speed = np.sum(vel * np.column_stack((np.cos(yaw), np.sin(yaw))), axis=1)
    return sample(a, np.column_stack((pos, yaw, speed)), t, 0.21)


def align(trial: Trial, streams: dict, frame: str) -> Run:
    """Initialize each window from MC pose and velocity, scoring yaw with the IMU."""
    t = trial.t
    imu, mc = streams[IMU], streams[ODOM]
    gyro = sample(imu, imu[:, 1:4], t, 0.025)
    angles = Rotation.from_quat(mc[:, 4:8]).as_euler("xyz")
    # These captures encode the linear twist in odom axes. Remove heading
    # from both pose and velocity to place the replay in a local yaw-zero frame.
    velocity = Rotation.from_euler("z", -angles[:, 2]).apply(mc[:, 8:11])
    pose = sample(mc, np.column_stack((angles[:, :2], velocity)), t, 0.08)
    good = np.isfinite(pose).all(1)
    initial = np.full((len(t), 10), np.nan)
    initial[good, :4] = Rotation.from_euler("xy", pose[good, :2]).as_quat(scalar_first=True)
    initial[:, 4:7] = pose[:, 2:5]
    initial[:, 7:] = gyro
    laser = laser_reference(streams[SLAM], frame, t) if frame else None
    phase = np.full((len(t), 4), "other", dtype="<U16")
    for span in trial.spans:
        v, a = smooth(t[span], trial.state[span, 1][:, WHEELS], 0.075)
        for j in range(4):
            phase[span, j] = phases(t[span], v[:, j], a[:, j])
    return Run(trial, initial, gyro[:, 2], laser, phase)


def resistance(runs: list[Run], drives: D1MaxActuators) -> tuple[Parameters, dict]:
    """Fit one robust speed/load point per steady interval to avoid dwell-time bias."""
    points = []
    kd = drives.wheel_modes["drive"]["kd"]
    for run in runs:
        trial = run.trial
        for start, end in estimate(trial, drives)["windows_s"]:
            if end > 160:
                continue
            j = np.flatnonzero((trial.t >= start) & (trial.t <= end))
            if not np.isfinite(run.gyro[j]).all() or np.mean(abs(run.gyro[j])) > 0.08:
                continue
            speed = trial.state[j, 1][:, WHEELS]
            echo = trial.cmd[j - 1][:, :, WHEELS]
            tau = echo[:, 2] + kd * (echo[:, 1] - speed)
            points.append([trial.name, start, end, float(speed.mean()), float(tau.mean())])
    x, y = np.array([p[-2:] for p in points], dtype=float).reshape(-1, 2).T
    if len(x) < 4 or np.ptp(abs(x)) < 2 or not x.min() < 0 < x.max():
        raise ValueError("Need steady segments covering both directions and multiple speeds.")
    design = np.column_stack((x, np.sign(x)))
    fit = least_squares(
        lambda p: design @ p - y, [0.05, 0.36], loss="soft_l1", f_scale=0.05, bounds=(0, np.inf)
    )
    if not fit.success:
        raise RuntimeError(fit.message)
    return Parameters(*np.round(fit.x, 4).tolist()), {
        "points": points,
        "rmse_Nm": float(np.mean(fit.fun**2) ** 0.5),
    }


def clips(run: Run, intervals: list | None = None) -> list[slice]:
    """Build non-overlapping 2 s windows without crossing data or mode boundaries."""
    trial = run.trial
    t = trial.t
    spans = trial.spans
    if intervals is not None:
        spans = []
        for start, end in intervals:
            i, j = np.searchsorted(t, [start, end])
            if (
                not any(s.start <= i < j <= s.stop for s in trial.spans)
                or t[j - 1] - t[i] < end - start - 0.02
            ):
                raise ValueError(f"Window {start}-{end} is missing or interrupted in {trial.name}.")
            spans.append(slice(i, j))
    result = []
    for span in spans:
        first = span.start
        while first < span.stop:
            if not np.isfinite(run.initial[first]).all():
                first += 1
                continue
            end = min(span.stop, np.searchsorted(t, t[first] + 2.0))
            if t[span.stop - 1] - t[end - 1] < 0.50:
                end = span.stop
            if t[end - 1] - t[first] >= 0.49 and np.isfinite(run.gyro[first:end]).all():
                result.append(slice(first, end))
            first = end
    if not result:
        raise ValueError(f"No usable replay windows in {trial.name}.")
    return result


def setup(params: Parameters) -> D1MaxActuators:
    """Construct an independent ground model for one candidate and prime inertia."""
    model = model_for(False, armature_scale=params.armature / 0.002)
    config = yaml.safe_load((ROBOT_DIR / "d1_max_actuators.yaml").read_text())
    config["wheel"]["delay_steps"] += params.delay
    config["flat_ground"] = {
        "damping": params.damping,
        "frictionloss": params.dry,
        "friction": [params.sliding, params.torsion, params.rolling],
    }
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "candidate.yaml"
        path.write_text(yaml.safe_dump(config))
        drives = D1MaxActuators(model, path)
    if not np.array_equal(WHEELS, drives.wheels) or not np.isclose(model.opt.timestep, 0.002):
        raise ValueError("Expected the D1 Max 2 ms model in the recorded 16-axis order.")
    drives.apply_flat_ground()
    return drives


def predict(drives: D1MaxActuators, run: Run, window: slice) -> np.ndarray:
    """Use measured state once, then roll out all 16 commands without corrections."""
    tr = run.trial
    i = window.start
    values, _ = rollout(
        drives.model,
        drives,
        tr.t[window],
        tr.cmd[window],
        tr.mode[window],
        tr.motion[i],
        tr.state[i, :2],
        base_state=run.initial[i],
    )
    return values


# Each process owns its simulator. Recordings are shared read-only on fork.
_RUNS: dict[str, Run] = {}


def initialize(runs: dict[str, Run]) -> None:
    """Install read-only run references in a worker process."""
    global _RUNS
    _RUNS = runs


def evaluate(task: tuple) -> list[np.ndarray]:
    """Return replay outputs in window order for one parameter set and recording."""
    params, key, windows = task
    drives = setup(params)
    return [predict(drives, _RUNS[key], s) for s in windows]


def metrics(run: Run, windows: list[slice], values: list[np.ndarray]) -> dict:
    """Pool wheel and IMU errors, excluding every initialization sample.

    For scans that cover an entire window, also measure forward speed and
    displacement relative to the initial laser heading. Gaps exclude only
    the corresponding laser window, never wheel or IMU samples.
    """
    tr = run.trial
    indices = np.concatenate([np.arange(s.start + 1, s.stop) for s in windows])
    pred = np.concatenate([p[1:] for p in values])
    wheel_err = pred[:, :4] - tr.state[indices, 1][:, WHEELS]
    yaw_err = pred[:, 4] - run.gyro[indices]
    masks = {
        name: run.phase[indices] == name
        for name in ("steady", "accelerating", "braking", "reversing", "stopped")
    }
    result = {
        "windows": len(windows),
        "frames": len(indices),
        "wheel_rmse": float(np.mean(wheel_err**2) ** 0.5),
        "gyro_rmse": float(np.mean(yaw_err**2) ** 0.5),
        "phase": {
            name: {
                "wheel_samples": int(mask.sum()),
                "rmse": float(np.mean(wheel_err[mask] ** 2) ** 0.5),
            }
            for name, mask in masks.items()
            if mask.any()
        },
    }
    if run.laser is not None:
        xy, speeds = [], []
        for s, p in zip(windows, values, strict=True):
            ref = run.laser[s]
            if not np.isfinite(ref).all():
                continue
            heading = ref[0, 2]
            c, b = np.cos(heading), np.sin(heading)
            measured = (ref[-1, :2] - ref[0, :2]) @ np.array([[c, -b], [b, c]])
            xy.append(np.linalg.norm(p[-1, 5:7] - measured))
            speeds.extend(p[1:, 7] - ref[1:, 3])
        if xy:
            result.update(
                laser_windows=len(xy),
                xy_end_rmse=float(np.mean(np.square(xy)) ** 0.5),
                forward_rmse=float(np.mean(np.square(speeds)) ** 0.5),
            )
    return result


def search(
    pool: ProcessPoolExecutor, run: Run, params: list[Parameters], intervals: list
) -> tuple[Parameters, list]:
    """Search a grid, keeping the reference if the combined RMSE falls by under 2%."""
    windows = clips(run, intervals)
    rows = []
    for p, values in zip(
        params, pool.map(evaluate, [(p, "mixed", windows) for p in params]), strict=True
    ):
        m = metrics(run, windows, values)
        score = float(np.hypot(m["wheel_rmse"], 4 * m["gyro_rmse"]))
        rows.append(
            {
                "parameters": asdict(p),
                "score": score,
                "wheel_rmse": m["wheel_rmse"],
                "gyro_rmse": m["gyro_rmse"],
            }
        )
    winner = min(rows, key=lambda x: x["score"])
    if winner["score"] >= 0.98 * rows[0]["score"]:
        winner = rows[0]
    print(f"Selected {winner}", flush=True)
    return Parameters(**winner["parameters"]), rows


def calibrate(pool: ProcessPoolExecutor, runs: dict[str, Run]) -> dict:
    """Select settings exclusively on the straight and mixed calibration runs."""
    mixed = runs["mixed"]
    resistance_fit, fit = resistance([runs["short"], mixed], setup(Parameters()))
    print(f"Resistance {resistance_fit}", flush=True)
    candidates = [
        replace(resistance_fit, sliding=x, torsion=y)
        for x, y in itertools.product(
            [0.8, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.55, 0.65, 1.0, 1.2], [0.005, 0.001, 0.015]
        )
    ]
    contact, turns = search(pool, mixed, candidates, TURNS)
    rolling, roll = search(
        pool,
        mixed,
        [replace(contact, rolling=r) for r in [0.0001, 0.0, 0.00025, 0.0005, 0.001]],
        TURNS + TRANSIENT,
    )
    candidates = [
        replace(rolling, armature=x, delay=y)
        for x, y in itertools.product([0.002, 0.0005, 0.001, 0.004, 0.008, 0.016], [0, 1, 2, 4])
    ]
    selected, dynamics = search(pool, mixed, candidates, TRANSIENT)
    return {
        "fit": fit,
        "turn_grid": turns,
        "rolling_grid": roll,
        "dynamic_grid": dynamics,
        "models": {
            "original": asdict(Parameters()),
            "previous": asdict(Parameters(dry=0.36)),
            "resistance": asdict(resistance_fit),
            "calibrated": asdict(selected),
        },
    }


def compare(pool: ProcessPoolExecutor, runs: dict[str, Run], models: dict) -> dict:
    """Compare all frozen candidates on identical windows with no further selection."""
    cases = {
        "transients_fit": ("mixed", TRANSIENT),
        "turns_fit": ("mixed", TURNS),
        "turns_sport": ("mixed", TEST_TURNS[:2]),
        "turns_crawl": ("mixed", TEST_TURNS[2:3]),
        "turns_knee_same": ("mixed", TEST_TURNS[3:]),
        "reverse_crawl": ("mixed", [(270.55, 274.6)]),
        "straight_knee_same": ("mixed", [(352.5, 370)]),
    }
    cases.update({key: (key, None) for key in runs if key not in ("mixed", "short")})
    result = {}
    for case, (key, intervals) in cases.items():
        run = runs[key]
        windows = clips(run, intervals)
        batches = [windows[i : i + 12] for i in range(0, len(windows), 12)]
        tasks = [(Parameters(**p), key, batch) for p in models.values() for batch in batches]
        answers = pool.map(evaluate, tasks)
        rows = {}
        for name in models:
            predictions = [p for _ in batches for p in next(answers)]
            rows[name] = metrics(run, windows, predictions)
        print(case, {name: round(m["wheel_rmse"], 4) for name, m in rows.items()}, flush=True)
        result[case] = rows
    return result


def continuous(run: Run, models: dict) -> dict:
    """Repeat the previous level-base open-loop crawl test without window resets."""
    tr = run.trial
    s = next(s for s in tr.spans if tr.t[s.start] <= 259.25 and tr.t[s.stop - 1] >= 274.6)
    if tr.motion[s.start] != "crawl":
        raise ValueError("Expected the December mixed run with a continuous crawl segment.")
    t = tr.t[s]
    result = {"initial_time_s": float(t[0])}
    for name, p in models.items():
        drives = setup(Parameters(**p))
        values, height = rollout(
            drives.model, drives, t, tr.cmd[s], tr.mode[s], "crawl", tr.state[s.start, :2]
        )
        error = values - tr.state[s, 1][:, WHEELS]
        row = {"min_base_height_m": height}
        for label, start, end in [("turn", 259.25, 269.5), ("reverse", 270.55, 274.6)]:
            mask = (t >= start) & (t < end)
            row[label + "_wheel_rmse"] = float(np.mean(error[mask] ** 2) ** 0.5)
        result[name] = row
    return result


# This benchmark targets specific recordings. Use trial names rather than glob
# order so that adding bags cannot change the calibration/validation split.
TRIALS = {
    "short": "trial_20261216_132519_jbbzq0fe",
    "mixed": "trial_20261218_153945_lgmwp9vh",
    "132624": "trial_20261216_132624_z7le0xh4",
    "145034": "trial_20261218_145034_oh4i2w9o",
}


def load_run(root: Path, name: str, axes: dict) -> Run:
    """Load a single recorded run from the dated capture archive."""
    bag = root / name.split("_")[1] / "d1_max_motor_capture" / name / "bag"
    trial = load_trial(bag, setup(Parameters()), axes)
    streams, frame = sensors(bag, trial.origin_ns)
    run = align(trial, streams, frame)
    print(f"{name}: {len(trial.t)} samples, SLAM frame {frame or 'unavailable'}", flush=True)
    return run


def main() -> None:
    """Run the four-recording benchmark and write a new report without overwriting."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--archive",
        type=Path,
        default=RESULTS.parent / "result_from_D1",
        help="Parent of the 20261216 and 20261218 capture directories.",
    )
    parser.add_argument(
        "--mapping",
        type=Path,
        default=RESULTS / "d1_max_replay/joint_mapping.yaml",
        help="Joint mapping generated from the December 16 recordings.",
    )
    parser.add_argument("--jobs", type=int, default=4, help="Number of CPU workers.")
    parser.add_argument("--output", type=Path, required=True, help="New JSON report path.")
    args = parser.parse_args()
    if args.output.exists() or args.jobs < 1:
        parser.error("Provide a new output path and a positive number of workers.")
    axes = yaml.safe_load(args.mapping.read_text())["axes"]
    with ProcessPoolExecutor(max_workers=min(4, args.jobs)) as pool:
        runs = dict(
            zip(
                TRIALS,
                pool.map(
                    load_run, [args.archive] * len(TRIALS), TRIALS.values(), [axes] * len(TRIALS)
                ),
                strict=True,
            )
        )
    with ProcessPoolExecutor(
        max_workers=args.jobs, initializer=initialize, initargs=(runs,)
    ) as pool:
        report = calibrate(pool, runs)
        report["scores"] = compare(pool, runs, report["models"])
    report["continuous_crawl"] = continuous(runs["mixed"], report["models"])
    report["trials"] = TRIALS
    report["intervals_s"] = {"transient": TRANSIENT, "turns": TURNS, "test_turns": TEST_TURNS}
    report["units"] = {
        "wheel_rmse": "rad/s",
        "gyro_rmse": "rad/s",
        "xy_end_rmse": "m",
        "forward_rmse": "m/s",
        "fit_points": ["trial", "start_s", "end_s", "mean_rad_s", "mean_Nm"],
    }
    report["mujoco_version"] = mj.__version__
    text = json.dumps(report, allow_nan=False, indent=2)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        stream.write(text + "\n")
    print(f"Saved {args.output}")


if __name__ == "__main__":
    main()
