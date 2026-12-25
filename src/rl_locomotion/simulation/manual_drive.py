"""Manual flat-ground driving through the 16 simulated D1 Max motors."""

from math import cos, sin, tau

import mujoco as mj
import numpy as np

from .actuators import D1MaxActuators
from .scene import D1MaxSimulation


class ManualDrive(D1MaxSimulation):
    """Drive with inward-facing knees and leg-assisted differential steering."""

    def __init__(self, model: mj.MjModel, *, profile: str = "original") -> None:
        """Bind a fresh flat-ground model and choose its initial actuator profile."""
        self._original = {name: getattr(model, name).copy() for name in (
            "dof_damping", "dof_frictionloss", "dof_armature", "geom_friction"
        )}
        super().__init__(model, profile=profile)
        self._comparison = "original" if profile == "flat_ground" else profile
        self.extra_loss = False
        self.calibrated = profile == "flat_ground"
        self.targets = np.zeros(4)
        sweep = np.zeros(model.nq)
        flex = np.zeros(model.nq)
        for name, side in zip(self.stems, self.side, strict=True):
            sweep[model.joint(name + "_ABAD_JOINT").qposadr[0]] = 0.06 * side
            flex[model.joint(name + "_KNEE_JOINT").qposadr[0]] = 0.08 * side
        self.sweep = sweep[self.leg_q]
        self.flex = flex[self.leg_q]
        self.reset()

    def reset(self) -> None:
        """Restore the shared stance and clear manual steering state."""
        super().reset()
        self.targets.fill(0)
        self.turn_phase = 0.0
        self.turn_blend = 0.0

    def _select_profile(self, profile: str) -> None:
        """Replace dynamics and command history while preserving the live pose."""
        for name, values in self._original.items():
            getattr(self.model, name)[:] = values
        mj.mj_setConst(self.model, mj.MjData(self.model))
        self.motors = D1MaxActuators(self.model, profile=profile)
        self.extra_loss = False
        self.calibrated = profile == "flat_ground"

    def toggle_loss(self) -> None:
        """Toggle the legacy additional loss, disabling the combined calibration."""
        enable = not self.extra_loss
        self._select_profile("original" if enable else self._comparison)
        if enable:
            self.model.dof_frictionloss[self.wheel_v] += 0.36
            self.extra_loss = True

    def toggle_calibration(self) -> None:
        """Toggle the flat-ground fit without stacking the legacy resistance."""
        self._select_profile(self._comparison if self.calibrated else "flat_ground")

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
