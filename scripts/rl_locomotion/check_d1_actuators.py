"""Check D1 Max drives in MuJoCo and optionally replay recorded joint effort."""

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from rl_locomotion.actuators import ROBOT_DIR, D1MaxActuators
from rl_locomotion.recordings import MAX_INTERVAL_NS, Recording, read_recording


def bench_spec() -> mujoco.MjSpec:
    """Load the explicit inertias without compiling high-resolution visual meshes."""
    spec = mujoco.MjSpec.from_file(str(ROBOT_DIR / "robot.xml"))
    for geom in list(spec.geoms):
        if geom.meshname and not (geom.contype or geom.conaffinity):
            spec.delete(geom)
    used = {geom.meshname for geom in spec.geoms}
    for mesh in list(spec.meshes):
        if mesh.name not in used:
            spec.delete(mesh)
    spec.option.gravity[:] = 0
    spec.option.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
    return spec


def check_axis(spec: mujoco.MjSpec, drives: D1MaxActuators, axis: int) -> None:
    """Lock the base and other joints at zero for a five-second step response."""
    rig = spec.copy()
    motor = drives.model.actuator(drives.ctrl_ids[axis])
    joint = drives.model.joint(motor.trnid[0])
    for key in list(rig.keys):
        rig.delete(key)
    for actuator in list(rig.actuators):
        if actuator.name != motor.name:
            rig.delete(actuator)
    for item in list(rig.joints):
        if item.name != joint.name:
            rig.delete(item)
    model = rig.compile()
    data = mujoco.MjData(model)
    dt = model.opt.timestep
    q, dq, q_ref, dq_ref = np.zeros((4, 16))
    wheel = axis in drives.wheels
    if wheel:
        dq_ref[axis] = 10.0
    else:
        q_ref[axis] = 0.05
    drives.reset()
    inactive = np.arange(16) != axis
    for _ in range(round(5.0 / dt)):
        q[axis], dq[axis] = data.qpos[0], data.qvel[0]
        effort = drives.step(q, dq, q_ref, dq_ref, dt, wheel_mode="drive")
        if np.any(effort[inactive]):
            raise AssertionError(f"Other axes received torque when testing {joint.name}.")
        data.ctrl[0] = effort[axis]
        mujoco.mj_step(model, data)
    if np.any(data.warning.number):
        raise AssertionError(f"MuJoCo reported warnings when testing {joint.name}.")
    if wheel:
        # At constant speed, drive torque balances the MJCF viscous damping.
        gains = drives.wheel_modes["drive"]
        expected = dq_ref[axis] * (gains["kd"] + gains["ff_per_rad_s"])
        expected /= gains["kd"] + model.dof_damping[0]
        np.testing.assert_allclose(data.qvel[0], expected, atol=1e-4)
        print(f"PASS  {joint.name}  target=10 rad/s  final={data.qvel[0]:.5f} rad/s")
    else:
        np.testing.assert_allclose(data.qpos[0], q_ref[axis], atol=1e-4)
        print(f"PASS  {joint.name}  target=0.05 rad  final={data.qpos[0]:.5f} rad")


def check_limits(drives: D1MaxActuators) -> None:
    """Verify positive and negative saturation on all 16 axes."""
    zero = np.zeros(16)
    model = drives.model
    dt = model.opt.timestep
    data = mujoco.MjData(model)
    for sign in (-1, 1):
        drives.reset()
        feedforward = sign * 2 * drives.limits
        # Let the drive settle if a short response time has been configured.
        for _ in range(round(1.0 / dt)):
            effort = drives.step(
                zero, zero, zero, zero, dt, wheel_mode="hold", feedforward=feedforward
            )
        np.testing.assert_allclose(effort, sign * drives.limits)
        data.ctrl[drives.ctrl_ids] = effort
        mujoco.mj_forward(model, data)
        np.testing.assert_allclose(data.qfrc_actuator[drives.dof_ids], effort)
    print("PASS  Positive and negative torque limits at all 16 joints")


def rollout(drives: D1MaxActuators) -> np.ndarray:
    """Reset to home, reverse all targets halfway through and return the trace."""
    model = drives.model
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    drives.reset()
    legs = drives.qpos_ids[drives.legs]
    wheels = drives.dof_ids[drives.wheels]
    home = data.qpos[legs].copy()
    delta = np.linspace(0.02, 0.06, 12) * np.tile([1, -1, 1], 4)
    speed = np.array([3.0, -2.0, 1.0, -4.0])
    trace = []
    for sign in (1, -1):
        for _ in range(round(1.0 / model.opt.timestep)):
            command = drives.apply(data, home + sign * delta, sign * speed)
            mujoco.mj_step(model, data)
            np.testing.assert_allclose(data.actuator_force[drives.ctrl_ids], command, atol=1e-10)
            trace.append(np.concatenate((data.qpos, data.qvel, command)))
        if np.any((data.qpos[legs] - home) * sign * delta <= 0):
            raise AssertionError("A leg did not move toward its target.")
        if np.any(data.qvel[wheels] * sign * speed <= 0):
            raise AssertionError("A wheel did not turn toward its target speed.")
    if np.any(data.warning.number) or not np.isfinite(trace).all():
        raise AssertionError("MuJoCo produced warnings or non-finite values.")
    return np.asarray(trace)


def predict_effort(
    drives: D1MaxActuators, recording: Recording, indices: np.ndarray, *, previous: bool
) -> np.ndarray:
    """Evaluate the configured kernels at measured states, resetting after every gap.

    Indices must be an ordered subset of recording.pairs. The echo alignment
    describes logging only. Hardware coordinates never enter the MuJoCo model.
    """
    predictions = np.empty((len(indices), 16))
    last = -1
    for row, now in enumerate(indices):
        if now - 1 != last:
            drives.reset()
        last = now
        idx = now - 1 if previous else now
        q, dq, _ = recording.state[now]
        target, speed, ff = recording.cmd[idx]
        predictions[row] = drives.step(
            q,
            dq,
            target,
            speed,
            (recording.stamps[now] - recording.stamps[now - 1]) * 1e-9,
            wheel_mode=recording.wheel[idx],
            motion=recording.motion[idx],
            feedforward=ff,
        )
    return predictions


def replay(drives: D1MaxActuators, bag: Path) -> None:
    """Compare same-frame and previous-frame echoes against reported effort."""
    rec = read_recording(bag, drives)
    pairs = rec.pairs
    if not len(pairs):
        raise ValueError(f"No usable consecutive command and state pairs in {bag}.")
    print(
        f"{bag.parent.name}  matched={len(rec.stamps)}  evaluated={len(pairs)}  "
        f"unmatched={rec.unmatched}  gaps={np.sum(np.diff(rec.stamps) > MAX_INTERVAL_NS)}  "
        f"ambiguous_wheel={np.sum(rec.wheel == '')}  excluded_motion={np.sum(rec.motion == '')}"
    )
    if not rec.has_motion:
        print("No MC stream. Assuming sport for this recording.")
    actual = rec.state[pairs, 2]
    for alignment in ("same", "previous"):
        errors = predict_effort(drives, rec, pairs, previous=alignment == "previous") - actual
        if not np.isfinite(errors).all():
            raise AssertionError(f"Non-finite replay error in {bag}.")
        for label, ids in (("legs", drives.legs), ("wheels", drives.wheels)):
            observed = actual[:, ids]
            residual = errors[:, ids]
            rmse = np.sqrt(np.mean(residual**2))
            # Center each joint separately so static offsets cannot inflate R2.
            total = np.sum((observed - observed.mean(axis=0)) ** 2)
            r2 = 1 - np.sum(residual**2) / total if total else float("nan")
            print(f"  {alignment:8} {label:6}  RMSE={rmse:.5f} N m  R2={r2:.6f}")


def main() -> None:
    """Run headless drive checks and print optional per-trial replay metrics."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--capture-root", type=Path, help="Directory containing trial_*/bag ROS 2 recordings."
    )
    args = parser.parse_args()
    spec = bench_spec()
    model = spec.compile()
    drives = D1MaxActuators(model)
    check_axis(spec, drives, drives.legs[0])
    check_axis(spec, drives, drives.wheels[0])
    check_limits(drives)
    trace = rollout(drives)
    np.testing.assert_array_equal(rollout(drives), trace)
    print(f"PASS  16-axis reversal and reset, {len(trace)} steps at {model.opt.timestep:g} s")
    if args.capture_root is not None:
        bags = sorted(args.capture_root.glob("trial_*/bag"))
        if not bags:
            parser.error(f"No trial_*/bag recordings under {args.capture_root}.")
        print("Reported joint effort conditioned on measured state (nominal units)")
        for bag in bags:
            replay(drives, bag)


if __name__ == "__main__":
    main()
