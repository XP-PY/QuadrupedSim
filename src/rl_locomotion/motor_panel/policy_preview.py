"""Evaluate the getup actor against paired D1 telemetry without advancing physics."""

from io import BytesIO
from pathlib import Path
from time import perf_counter

import numpy as np
import torch

from .. import ROBOT_DIR
from ..rl.runners.rsl_rl import _inference
from .udp_jog import axis_profiles


class PolicyPreview:
    """Maintain a single history of predictions independent of browser polling."""

    def __init__(self, checkpoint: Path, model):
        """Load the evaluation actor and check its axes against the mirror mapping."""
        torch.set_num_threads(1)
        # Keep the exact bytes used for inference, even if a new run replaces the file.
        self.checkpoint = checkpoint.read_bytes()
        self.env, runner, steps = _inference(BytesIO(self.checkpoint))
        self.policy = runner.get_inference_policy("cpu")
        self.dt = self.env.dt
        motors = self.env.robot.motors
        if model.mapping is None or motors.hardware_names != model.names:
            raise ValueError("Getup preview requires matching D1 axes and an encoder mapping.")
        self.sign, self.offset = model.mapping
        # The actor groups all legs before all wheels. The panel interleaves them.
        self.order = np.argsort(np.r_[motors.legs, motors.wheels])
        self.previous = None
        cfg = self.env.cfg
        gains = []
        for group in motors.groups:
            profiles = axis_profiles(group, motors.motion_gains, motors.wheel_modes)
            gains.append(profiles[cfg["wheel_mode"] if group == "wheel" else cfg["motion"]])
        self.config = dict(checkpoint=checkpoint.name, steps=steps, hz=1 / self.dt,
                           legScale=cfg["leg_scale_rad"], wheelScale=cfg["wheel_scale_rad_s"],
                           motion=cfg["motion"], wheelMode=cfg["wheel_mode"], gains=gains)
        self.metadata = dict(training=runner.config, inputs=runner.inputs, policy=self.config,
                             axes=[dict(name=name, joint=model.axes[i]["joint"],
                                        sign=float(self.sign[i]), offset_rad=float(self.offset[i]),
                                        actor_index=int(self.order[i]), wheel=i in motors.wheels)
                                   for i, name in enumerate(model.names)])
        self.calibration = (ROBOT_DIR / cfg["calibration"]).read_text(encoding="utf-8")

    @torch.inference_mode()
    def predict(self, frame, arrival, *, trace=None, applied=None):
        """Predict once per new joint frame, restarting history after a feedback gap.

        Args:
            frame: Validated encoder data in hardware order and the nearest central IMU.
            arrival: Monotonic reception time in seconds.
            trace: Optional output dictionary for the recorder. Vectors retain
                their original network order and the observation precedes inference.
            applied: Last transmitted normalized action in hardware order,
                initially all zeros during a trial. None for ordinary preview.

        Returns:
            Status and, for a valid pair, normalized actions and absolute MJCF
            targets in panel order. Wheels use rad/s and leg joints use rad.
        """
        previous = self.previous
        if applied is None:
            self.previous = None
        imu = frame.get("imu")
        if not imu or imu.get("quaternion") is None or imu.get("gyro") is None:
            return dict(status="missing")
        stamp = int(frame["stamp"])
        try:
            skew = (int(imu["stamp"]) - stamp) / 1e6
            quat = np.asarray(imu["quaternion"], dtype=float)
            gyro = np.asarray(imu["gyro"], dtype=float)
        except (KeyError, TypeError, ValueError, OverflowError):
            return dict(status="invalid")
        if abs(skew) > 10:
            return dict(status="skew", skewMs=skew)
        if (quat.shape != (4,) or gyro.shape != (3,) or not np.isfinite(gyro).all()
                or not 0.9 <= np.linalg.norm(quat) <= 1.1):
            return dict(status="invalid", skewMs=skew)

        start = perf_counter()
        env = self.env
        data, motors = env.robot.data, env.robot.motors
        data.qpos[3:7] = quat / np.linalg.norm(quat)
        data.qvel[3:6] = gyro
        data.qpos[motors.qpos_ids] = self.sign * frame["q"] + self.offset
        data.qvel[motors.dof_ids] = self.sign * frame["v"]
        reset = previous is None or arrival - previous[0] > 0.1 or stamp - previous[1] > 100_000_000
        if applied is not None:
            # Dropped observations must never feed an unsent prediction back to the actor.
            env.last_action[0, self.order] = torch.as_tensor(applied, dtype=torch.float32)
        elif reset:
            env.last_action.zero_()
        # The CPU environment exposes these same arrays as zero-copy tensors.
        obs = env._observe()
        if not torch.isfinite(obs["policy"]).all():
            return dict(status="invalid", skewMs=skew)
        if trace is not None:
            trace.update(observation=obs["policy"][0].tolist(), reset=reset)
        output = self.policy(obs)
        if not torch.isfinite(output).all():
            return dict(status="invalid", skewMs=skew)
        action = output.clamp(-1, 1)
        if trace is not None:
            trace.update(raw=output[0].tolist(), action=action[0].tolist())
        legs, wheels = env.targets(action)
        env.last_action.copy_(action)
        self.previous = (arrival, stamp)
        targets = torch.cat((legs, wheels), dim=1)[0].numpy()[self.order]
        return dict(status="ok", skewMs=skew, inferenceMs=(perf_counter() - start) * 1000,
                    targets=targets.tolist(), action=action[0].numpy()[self.order].tolist())
