"""Manual flat-ground driving through the 16 simulated D1 Max motors."""

from math import cos, sin, tau

import mujoco as mj
import numpy as np

from .actuators import D1MaxActuators


class ManualDrive:
    """Drive with inward-facing knees and leg-assisted differential steering."""

    def __init__(self, model: mj.MjModel) -> None:
        """Bind one flat-ground model and initialize its independent drive state."""
        self.model = model
        self.data = mj.MjData(model)
        self.base = self.data.body("BASE_LINK")
        self.motors = motors = D1MaxActuators(model)
        self.leg_q = motors.qpos_ids[motors.legs]
        self.leg_v = motors.dof_ids[motors.legs]
        self.wheel_v = motors.dof_ids[motors.wheels]
        self.original_loss = model.dof_frictionloss[self.wheel_v].copy()
        self._original_damping = model.dof_damping[self.wheel_v].copy()
        self._contacts = motors.wheel_contact_ids()
        self._original_friction = model.geom_friction[self._contacts].copy()
        self.extra_loss = False
        self.calibrated = False
        self.targets = np.zeros(4)
        # Resolve the sides from the MJCF names, independently of YAML vector order.
        stems = [
            model.actuator(i).name.removesuffix("_FOOT_MOTOR")
            for i in motors.ctrl_ids[motors.wheels]
        ]
        self.side = np.array([1 if name.endswith("R") else -1 for name in stems])
        self.tires = [model.geom(name + "_FOOT_LINK_collision").id for name in stems]
        self.home = model.key("home").id
        stance = model.key_qpos[self.home].copy()
        sweep = np.zeros(model.nq)
        flex = np.zeros(model.nq)
        # The generic home keyframe bends the knees outward. Use a symmetric
        # approximation of the mapped captures in MJCF radians for manual driving.
        for name, side in zip(stems, self.side, strict=True):
            front = 1 if name.startswith("F") else -1
            roll = model.joint(name + "_ABAD_JOINT").qposadr[0]
            hip = model.joint(name + "_HIP_JOINT").qposadr[0]
            knee = model.joint(name + "_KNEE_JOINT").qposadr[0]
            stance[roll] = -0.025 * side
            stance[hip] = 0.60 * front
            stance[knee] = -1.16 * front
            sweep[roll] = 0.06 * side
            flex[knee] = 0.08 * side
        self.stance = stance[self.leg_q]
        self.sweep = sweep[self.leg_q]
        self.flex = flex[self.leg_q]
        self.leg_limits = model.jnt_range[model.dof_jntid[self.leg_v]].T
        self.reset()

    def reset(self) -> None:
        """Place the tires on the plane and clear commands and motor histories."""
        model, data = self.model, self.data
        mj.mj_resetDataKeyframe(model, data, self.home)
        data.qpos[self.leg_q] = self.stance
        mj.mj_forward(model, data)
        # Cylinder axes tilt with hip abduction. Include the lower rim in the height.
        tilt = np.abs(data.geom_xmat[self.tires, 8])
        radius, half_width = model.geom_size[self.tires, :2].T
        bottom = data.geom_xpos[self.tires, 2] - half_width * tilt - radius * np.sqrt(1 - tilt**2)
        data.qpos[2] -= bottom.min()
        mj.mj_forward(model, data)
        self.targets.fill(0)
        self.turn_phase = 0.0
        self.turn_blend = 0.0
        self.motors.reset()

    def _restore_ground(self) -> None:
        """Restore the original model values before switching either comparison on."""
        self.model.dof_damping[self.wheel_v] = self._original_damping
        self.model.dof_frictionloss[self.wheel_v] = self.original_loss
        self.model.geom_friction[self._contacts] = self._original_friction
        self.extra_loss = self.calibrated = False

    def toggle_loss(self) -> None:
        """Toggle the legacy additional loss, disabling the combined calibration."""
        enable = not self.extra_loss
        self._restore_ground()
        if enable:
            self.model.dof_frictionloss[self.wheel_v] += 0.36
            self.extra_loss = True

    def toggle_calibration(self) -> None:
        """Toggle the flat-ground fit without stacking the legacy resistance."""
        if self.calibrated:
            self._restore_ground()
        else:
            self.motors.apply_flat_ground()
            self.extra_loss = False
            self.calibrated = True

    def _leg_targets(self, turn: int) -> np.ndarray:
        """Blend a steering motion into the stance and advance its phase by one step."""
        dt = self.model.opt.timestep
        # At the recorded wheelbase, a rigid stance resists yaw. The captures
        # show hip roll near 2.6 Hz in turns. This simulation-only approximation
        # alternates the load on diagonal wheels without reversing knee flexion.
        self.turn_blend = np.clip(self.turn_blend + (dt if turn else -dt) / 0.16, 0.0, 1.0)
        if not self.turn_blend:
            self.turn_phase = 0.0
            return self.stance
        self.turn_phase = (self.turn_phase + tau * 2.6 * dt * turn) % tau
        offset = self.sweep * cos(self.turn_phase) + self.flex * sin(self.turn_phase)
        return self.stance + self.turn_blend * offset

    def step(self, forward: int, turn: int) -> None:
        """Advance one physics step with signed forward and left inputs in {-1, 0, 1}."""
        data = self.data
        # Outer posture feedback changes the position requests to the existing drives.
        # These simulation-only gains provide support as the load shifts during braking.
        reference = self._leg_targets(turn)
        error = reference - data.qpos[self.leg_q]
        legs = reference + 6.0 * error - 0.20 * data.qvel[self.leg_v]
        legs = np.clip(legs, *self.leg_limits)
        if forward or turn:
            # Overcome lateral tire scrub, then reduce differential speed as yaw builds.
            differential = 8.0 * turn - 3.0 * data.qvel[5] if turn else 0.0
            target = 6.2 * forward + self.side * differential
            limit = 140.0 * self.model.opt.timestep
            self.targets += np.clip(target - self.targets, -limit, limit)
            mode = "drive"
        else:
            self.targets.fill(0)
            mode = "hold"
        self.motors.apply(data, legs, self.targets, wheel_mode=mode)
        mj.mj_step(self.model, data)
