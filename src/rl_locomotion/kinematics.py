"""Offline, output-side kinematic calibration for D1 Max wheel-legged captures."""

from dataclasses import dataclass
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore
from scipy.interpolate import interp1d
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .actuators import ROBOT_DIR

JOINT = "/joint_shm_controller/joint_states"
ODOM = "/odom/mc_odom"
LASER = "/kiss_slam/odometry"
LEGS = ("FAR", "FBL", "RAR", "RBL")
AXES = tuple(f"{leg}_{part}" for leg in LEGS for part in ("ABAD", "HIP", "KNEE", "FOOT"))
WHEELS = np.arange(3, 16, 4)


@dataclass
class Motion:
    """Recorded quantities on the joint header time grid.

    Attributes:
        trial: Recording directory name.
        time: Seconds since the first joint message on the shared interval.
        q: Raw angles in radians, shape (N, 16), wheel encoders unwrapped.
        dq: Reported velocities in rad/s in the same order.
        base: Base xyz in m and roll, pitch, unwrapped yaw in rad, shape (N, 6).
        omega: Body angular velocity in rad/s, shape (N, 3).
        forward: Laser-derived base forward speed in m/s, shape (N,).
    """

    trial: str
    time: np.ndarray
    q: np.ndarray
    dq: np.ndarray
    base: np.ndarray
    omega: np.ndarray
    forward: np.ndarray


def joint_names() -> tuple[str, ...]:
    """Resolve hardware names in FR, FL, BR, BL order from the drive mapping."""
    rows = yaml.safe_load((ROBOT_DIR / "d1_max_actuators.yaml").read_text())["axes"]
    names = {stem: name for stem, name, _ in rows}
    if len(rows) != 16 or set(names) != set(AXES) or len(set(names.values())) != 16:
        raise ValueError("Expected a unique hardware name for each D1 Max axis.")
    return tuple(names[stem] for stem in AXES)


def _messages(bag: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Read named encoder arrays and two odometry streams using ROS header times."""
    names = joint_names()
    streams = {JOINT: [], ODOM: [], LASER: []}
    store = get_typestore(Stores.ROS2_HUMBLE)
    with Reader(bag) as reader:
        selected = [conn for conn in reader.connections if conn.topic in streams]
        if {c.topic for c in selected} != streams.keys():
            raise ValueError(f"Missing joint, motion controller or laser odometry topic in {bag}.")
        for conn, _, raw in reader.messages(connections=selected):
            msg = store.deserialize_cdr(raw, conn.msgtype)
            stamp = msg.header.stamp
            time = stamp.sec + stamp.nanosec * 1e-9
            if conn.topic == JOINT:
                if len(msg.name) != 16 or set(msg.name) != set(names):
                    raise ValueError(f"Unexpected joint names at {time}.")
                order = [msg.name.index(name) for name in names]
                values = np.stack((msg.position, msg.velocity))
                if values.shape != (2, 16):
                    raise ValueError(f"Incomplete joint sample at {time}.")
                row = values[:, order].ravel()
            else:
                expected = "rslidar_head" if conn.topic == LASER else "base_link"
                if msg.child_frame_id != expected:
                    raise ValueError(f"Expected {expected} odometry, got {msg.child_frame_id}.")
                p, r = msg.pose.pose.position, msg.pose.pose.orientation
                w = msg.twist.twist.angular
                row = [p.x, p.y, p.z, r.x, r.y, r.z, r.w, w.x, w.y, w.z]
            streams[conn.topic].append([time, *row])
    for key, rows in streams.items():
        if len(rows) < 3 or not np.isfinite(rows).all():
            raise ValueError(f"Missing or invalid samples on {key}.")
        gaps = np.diff(np.asarray(rows)[:, 0])
        if gaps.min() <= 0 or gaps.max() > {JOINT: 0.025, ODOM: 0.08, LASER: 0.25}[key]:
            raise ValueError(f"Non-increasing timestamps or excessive gaps on {key}.")
    return np.asarray(streams[JOINT]), np.asarray(streams[ODOM]), np.asarray(streams[LASER])


def read_motion(bag: Path) -> Motion:
    """Align measured joints and base poses without extrapolating beyond the capture."""
    joint, odom, laser = _messages(bag)
    start = joint[0, 0]
    for stream in (joint, odom, laser):
        stream[:, 0] -= start
    # Approximate the middle of a 10 Hz sweep from its start timestamp.
    laser[:, 0] += 0.05
    lo, hi = max(odom[0, 0], laser[0, 0]), min(odom[-1, 0], laser[-1, 0])
    joint = joint[(joint[:, 0] >= lo) & (joint[:, 0] <= hi)]
    if len(joint) < 3:
        raise ValueError(f"No usable joint/odometry overlap in {bag}.")
    t = joint[:, 0]
    q = joint[:, 1:17].copy()
    q[:, WHEELS] = np.unwrap(q[:, WHEELS], axis=0)

    # Front AIRY mounting pose in BASE_LINK from the standard D1 Max URDF.
    mount = Rotation.from_euler("y", np.pi / 2)
    rot = mount * Rotation.from_quat(laser[:, 4:8]) * mount.inv()
    center = mount.apply(laser[:, 1:4]) - rot.apply([0.4043, 0.0, -0.0377])
    yaw = np.unwrap(rot.as_euler("xyz")[:, 2])
    planar = gaussian_filter1d(np.column_stack((center[:, :2], yaw)), 1.0, axis=0)
    xyh = interp1d(laser[:, 0], planar, axis=0)(t)
    xyh -= xyh[0].copy()
    # The controller estimates height and attitude at a higher rate than SLAM.
    tilt = Rotation.from_quat(odom[:, 4:8]).as_euler("xyz")[:, :2]
    body = interp1d(odom[:, 0], np.column_stack((odom[:, 3], tilt, odom[:, 8:11])), axis=0)(t)
    base = np.column_stack((xyh[:, :2], body[:, :3], xyh[:, 2]))
    heading = np.column_stack((np.cos(xyh[:, 2]), np.sin(xyh[:, 2])))
    forward = np.sum(heading * np.gradient(xyh[:, :2], t, axis=0), axis=1)
    return Motion(bag.parent.name, t, q, joint[:, 17:], base, body[:, 3:], forward)


def joint_ids(model: mj.MjModel) -> np.ndarray:
    """Resolve joint indices by name, independent of MJCF declaration order."""
    return np.array([model.joint(f"{name}_JOINT").id for name in AXES])


def poses(motion: Motion, sign: np.ndarray, offset: np.ndarray) -> np.ndarray:
    """Return base xyz, quaternion wxyz and joint angles for kinematic replay."""
    attitude = Rotation.from_euler("xyz", motion.base[:, 3:]).as_quat(scalar_first=True)
    return np.column_stack((motion.base[:, :3], attitude, sign * motion.q + offset))


def _smooth(motion: Motion, values: np.ndarray) -> np.ndarray:
    """Match high-rate measurements to the approximate 0.10 s laser smoothing scale."""
    return gaussian_filter1d(values, 0.1 / np.median(np.diff(motion.time)), axis=0)


def _correlations(motion: Motion) -> np.ndarray:
    """Correlate each raw wheel speed with forward travel during low yaw rates."""
    straight = np.abs(motion.omega[:, 2]) < 0.08
    speed = _smooth(motion, motion.dq[:, WHEELS])
    if straight.sum() < 100 or np.std(motion.forward[straight]) < 0.025:
        raise ValueError(f"Insufficient straight-line motion in {motion.trial}.")
    corr = np.corrcoef(np.column_stack((motion.forward, speed))[straight].T)[0, 1:]
    if not np.isfinite(corr).all() or np.any(abs(corr) < 0.6):
        raise ValueError(f"Ambiguous wheel directions in {motion.trial}.")
    return corr


def _residuals(
    model: mj.MjModel, motion: Motion, sign: np.ndarray, offset: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Measure signed tire clearances and approximate longitudinal rolling residuals.

    Use the actual cylinder support height for tilted wheels. Evaluate the
    longitudinal velocity at the nominal tire radius, allowing lateral slip.
    No joint angle or body height is adjusted to force ground contact.
    """
    data = mj.MjData(model)
    ids = joint_ids(model)
    base = model.joint("floating_base")
    wheel = [model.geom(f"{leg}_FOOT_LINK_collision").id for leg in LEGS]
    radius, half_width = model.geom_size[wheel, :2].T
    trajectory = poses(motion, sign, offset)
    velocity = np.gradient(motion.base[:, :3], motion.time, axis=0)
    gap = np.empty((len(trajectory), 4))
    twist = np.empty((len(trajectory), 4, 6))
    axes = np.empty((len(trajectory), 4, 3))
    for i, row in enumerate(trajectory):
        data.joint(base.id).qpos[:] = row[:7]
        data.qpos[model.jnt_qposadr[ids]] = row[7:]
        data.joint(base.id).qvel[:3] = velocity[i]
        data.joint(base.id).qvel[3:] = motion.omega[i]
        data.qvel[model.jnt_dofadr[ids]] = motion.dq[i] * sign
        mj.mj_forward(model, data)
        axes[i] = data.xaxis[ids[WHEELS]]
        gap[i] = data.geom_xpos[wheel, 2]
        for j, geom in enumerate(wheel):
            mj.mj_objectVelocity(model, data, mj.mjtObj.mjOBJ_GEOM, geom, twist[i, j], 0)
    tilt = np.abs(axes[:, :, 2])
    gap -= half_width * tilt + radius * np.sqrt(np.maximum(0, 1 - tilt**2))
    tangent = np.cross(axes, [0, 0, 1])
    tangent /= np.linalg.norm(tangent, axis=2, keepdims=True)
    speed = (twist[:, :, 3:] * tangent).sum(axis=2)
    spin = (twist[:, :, :3] * axes).sum(axis=2)
    # Laser translation is already smoothed. Smooth only the fast relative motion.
    reference = (velocity[:, None, :] * tangent).sum(axis=2)
    slip = reference + _smooth(motion, speed - reference - radius * spin)
    return gap, slip


def _rms(values: np.ndarray) -> float:
    """Compute the root mean square over all supplied samples."""
    return float(np.sqrt(np.mean(np.square(values))))


def _height_fit(
    model: mj.MjModel, motions: list[Motion], sign: np.ndarray, offset: np.ndarray
) -> dict:
    """Test how strongly flat-ground data constrain three symmetric zero offsets.

    Fit each recording separately. Hold the measured base pose fixed, reduce
    the influence of lifted wheels with a robust loss and repeat with a small
    ground-height perturbation. This diagnostic never changes the replay.
    """
    ids = joint_ids(model)
    data = mj.MjData(model)
    wheels = [model.geom(f"{leg}_FOOT_LINK_collision").id for leg in LEGS]
    radius, width = model.geom_size[wheels, :2].T
    trials = {}
    for motion in motions:
        # Five samples per second are sufficient for this static sensitivity test.
        times = np.arange(motion.time[0], motion.time[-1], 0.2)
        indices = np.searchsorted(motion.time, times)
        trials[motion.trial] = poses(motion, sign, offset)[indices]

    def clearance(delta: np.ndarray, rows: np.ndarray) -> np.ndarray:
        """Return the four signed cylinder clearances in mm at each sampled pose."""
        change = np.sign(offset) * np.tile(np.radians([*delta, 0]), 4)
        gaps = np.empty((len(rows), 4))
        for i, row in enumerate(rows):
            data.joint("floating_base").qpos[:] = row[:7]
            data.qpos[model.jnt_qposadr[ids]] = row[7:] + change
            mj.mj_fwdPosition(model, data)
            tilt = np.abs(data.xaxis[ids[WHEELS], 2])
            gaps[i] = data.geom_xpos[wheels, 2] - width * tilt - radius * np.sqrt(1 - tilt**2)
        return gaps.ravel() * 1000

    def residual(delta: np.ndarray, rows: np.ndarray, floor_mm: float) -> np.ndarray:
        """Compare the nominal tire surface with a hypothesized horizontal floor."""
        return clearance(delta, rows) - floor_mm

    nominal = np.degrees(np.abs(offset[:3]))
    fits = {}
    for name, rows in trials.items():
        fits[name] = []
        for floor in (0, -3, 3):
            fit = least_squares(
                residual,
                np.zeros(3),
                args=(rows, floor),
                bounds=(-5, 5),
                loss="soft_l1",
                f_scale=2.0,
                ftol=1e-6,
                xtol=1e-5,
                max_nfev=90,
            )
            if not fit.success:
                raise RuntimeError(f"Height fit did not converge on {name}.")
            fits[name].append(
                {
                    "floor_mm": floor,
                    "absolute_offsets_deg": (nominal + fit.x).round(4).tolist(),
                    "p95_abs_mm": {
                        key: float(np.percentile(np.abs(residual(fit.x, trial, floor)), 95))
                        for key, trial in trials.items()
                    },
                }
            )
    return {
        "scope": "Sensitivity only. Do not apply these estimates on top of the replay offsets.",
        "assumptions": "Flat floor, fixed measured base, shared magnitudes, +/-5 deg search, 5 Hz samples.",
        "order": ["hip_roll", "hip_pitch", "knee_pitch"],
        "nominal_deg": nominal.round(4).tolist(),
        "fitted_by_trial": fits,
    }


def calibrate(model: mj.MjModel, motions: list[Motion]) -> tuple[np.ndarray, np.ndarray, dict]:
    """Select a shared candidate transform and quantify its alternatives on each run.

    The folded posture in the SDK guide (p. 6) has inward knees. Page 35 shows
    the straight zero pose. Assume the raw leg references correspond to the
    rounded mechanical limits. Neither an encoder index nor a surveyed physical
    zero is present in the bags, so the offsets remain hypotheses.
    """
    corr = np.array([_correlations(m) for m in motions])
    if not np.all(np.sign(corr) == np.sign(corr[0])):
        raise ValueError("Wheel direction estimates disagree between recordings.")
    # Rows follow FR, FL, BR, BL. Each entry is a raw angle at the hypothesized
    # straight reference. Continuous wheel phase is arbitrary for a round tire.
    reference = np.deg2rad(
        [[30, -140, -160, 0], [-30, 140, 160, 0], [-30, 140, 160, 0], [30, -140, -160, 0]]
    ).ravel()
    sign = np.array([[1, 1, -1, 1], [1, -1, 1, 1]] * 2, dtype=float).ravel()
    sign[WHEELS] = np.sign(corr[0])
    roll = np.arange(0, 16, 4)
    gaps = []
    for direction in (1, -1):
        sign[roll] = direction
        gaps.append([_residuals(model, m, sign, -sign * reference)[0] for m in motions])
    # Center on each trial to suppress a constant height or tire-radius error.
    spreads = np.array([[g.std(axis=0) for g in test] for test in gaps])
    sign[roll] = np.where(spreads[0].mean(0) < spreads[1].mean(0), 1, -1)
    offset = -sign * reference
    mirror = sign.copy()
    mirror.reshape(4, 4)[:, 1:3] *= -1
    report = {
        "status": "offline_candidate",
        "position_rule": "q_mjcf = sign * q_raw + offset_rad",
        "velocity_rule": "dq_mjcf = sign * dq_raw",
        "leg_reference": "Mechanical-limit hypothesis (30/140/160 deg). Inward knees per SDK guide p. 6.",
        "wheel_phase": "Unwrapped encoder angle. Zero offset is a display convention, physical index unknown.",
        "base": "Front KISS-SLAM xy/yaw, 50 ms midpoint assumption, MC odometry z/roll/pitch.",
        "scope": "Offline visualization only. Absolute zeros and physical contact are unverified.",
        "height_metric": "Signed bottom of the collision cylinder relative to the z=0 plane.",
        "rolling_metric": "Longitudinal wheel-center speed minus radius times axial angular rate.",
        "wheel_order": list(LEGS),
        "axes": {
            name: {"joint": stem + "_JOINT", "sign": int(s), "offset_rad": float(b) if b else 0.0}
            for name, stem, s, b in zip(joint_names(), AXES, sign, offset, strict=True)
        },
        "trials": {},
    }
    ids = joint_ids(model)
    limited = model.jnt_limited[ids].astype(bool)
    lower, upper = model.jnt_range[ids[limited]].T
    for i, m in enumerate(motions):
        gap, slip = _residuals(model, m, sign, offset)
        _, other = _residuals(model, m, mirror, -mirror * reference)
        angles = (m.q * sign + offset)[:, limited]
        report["trials"][m.trial] = {
            "samples": len(m.time),
            "duration_s": float(np.ptp(m.time)),
            "largest_joint_interval_ms": float(np.diff(m.time).max() * 1000),
            "joint_limit_violations": int(np.count_nonzero((angles < lower) | (angles > upper))),
            "wheel_forward_correlation": (corr[i] * sign[WHEELS]).tolist(),
            "roll_positive_height_std_mm": (1000 * spreads[0, i]).tolist(),
            "roll_negative_height_std_mm": (1000 * spreads[1, i]).tolist(),
            "wheel_ground_median_mm": (1000 * np.median(gap, axis=0)).tolist(),
            "wheel_ground_abs_p95_mm": float(np.percentile(np.abs(gap), 95) * 1000),
            "wheel_ground_abs_max_mm": float(np.max(np.abs(gap)) * 1000),
            "rolling_rmse_inward_m_s": _rms(slip),
            "rolling_rmse_outward_m_s": _rms(other),
        }
    report["zero_fit_diagnostic"] = _height_fit(model, motions, sign, offset)
    return sign, offset, report
