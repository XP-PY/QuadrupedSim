"""Integration diagnostic for the D1 Max simulation."""

import numpy as np

from ..environment import D1MaxEnv


class DiagnosticEnv(D1MaxEnv):
    """Exercise the physics-to-PPO data path without a locomotion objective."""

    def outcome(self, action: np.ndarray) -> tuple[float, bool, dict]:
        """Provide a finite test signal from the last applied joint torques."""
        motors = self.robot.motors
        effort = self.robot.data.ctrl[motors.ctrl_ids] / motors.limits
        mean_square = float(np.mean(np.square(effort)))
        return -mean_square, False, {"normalized_effort_sq": mean_square}
