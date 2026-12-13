"""Move the standing D1 Max model in response to planar velocity commands."""

from math import ceil, cos, sin

import mujoco
import numpy as np


class ManualMotion:
    """Integrate body-frame commands and reject poses that penetrate obstacles."""

    def __init__(self, model, data, joint, config):
        """Place the robot at the configured spawn pose and start at rest."""
        self._model = model
        self._data = data
        qpos_address = int(joint.qposadr[0])
        dof_address = int(joint.dofadr[0])
        self._qpos = data.qpos[qpos_address:qpos_address + 7]
        self._qvel = data.qvel[dof_address:dof_address + 6]
        self._qacc = data.qacc[dof_address:dof_address + 6]
        self._robot_geoms = model.body_rootid[model.geom_bodyid] == int(joint.bodyid[0])
        self._floor = model.geom(config.get("floor_geom", "ground")).id
        self._pose = np.asarray(config["spawn_xy_yaw"], dtype=float)
        self._timeout_s = float(config.get("command_timeout_s", 0.6))
        self._max_linear = float(config.get("max_linear_mps", 0.6))
        self._max_yaw = float(config.get("max_yaw_radps", 0.8))
        if self._pose.shape != (3,) or not np.isfinite(self._pose).all():
            raise ValueError("Manual spawn_xy_yaw must contain finite [x, y, yaw] values.")
        if not all(0 < value < np.inf for value in (self._timeout_s, self._max_linear, self._max_yaw)):
            raise ValueError("Manual command timeout and speed limits must be finite and positive.")
        self._time_s = 0.0
        self._expires_s = 0.0
        self._command = np.zeros(3)
        self._set_pose(self._pose)
        if self._intersects_obstacle():
            raise ValueError("Manual motion spawn pose intersects an obstacle.")

    def set_command(self, elapsed_s, linear_x, linear_y, angular_z):
        """Apply a new velocity at its receipt time and refresh its expiry."""
        self.advance(elapsed_s)
        command = np.array([linear_x, linear_y, angular_z], dtype=float)
        if not np.isfinite(command).all():
            self._command.fill(0.0)
            self._expires_s = elapsed_s
            return False
        speed = np.hypot(*command[:2])
        if speed > self._max_linear:
            command[:2] *= self._max_linear / speed
        command[2] = np.clip(command[2], -self._max_yaw, self._max_yaw)
        self._command = command
        self._expires_s = elapsed_s + self._timeout_s
        return True

    def advance(self, elapsed_s):
        """Advance the free joint and write world linear and body angular derivatives."""
        dt = elapsed_s - self._time_s
        if dt <= 0:
            return
        active_dt = min(elapsed_s, self._expires_s) - self._time_s
        moving = active_dt > 0 and self._command.any()
        unobstructed = self._integrate(active_dt) if moving else False
        velocity = np.zeros(6)
        if unobstructed and elapsed_s < self._expires_s:
            vx, vy, yaw_rate = self._command
            yaw = self._pose[2]
            velocity[[0, 1, 5]] = (cos(yaw) * vx - sin(yaw) * vy, sin(yaw) * vx + cos(yaw) * vy, yaw_rate)
        self._qacc[:] = (velocity - self._qvel) / dt
        self._qvel[:] = velocity
        self._time_s = elapsed_s

    def _integrate(self, duration_s):
        """Sweep a velocity step through small poses and stop at first contact."""
        vx, vy, yaw_rate = self._command
        # Bound translation and swivel to detect thin obstacles even after a slow scan.
        steps = ceil(duration_s * max(50.0, np.hypot(vx, vy) / 0.01, abs(yaw_rate) / 0.02))
        dt = duration_s / steps
        for _ in range(steps):
            yaw = self._pose[2] + yaw_rate * dt / 2
            candidate = self._pose + dt * np.array([cos(yaw) * vx - sin(yaw) * vy,
                                                    sin(yaw) * vx + cos(yaw) * vy, yaw_rate])
            self._set_pose(candidate)
            if self._intersects_obstacle():
                self._set_pose(self._pose)
                return False
            self._pose = candidate
        return True

    def _set_pose(self, pose):
        """Set planar position and yaw while preserving the standing height."""
        self._qpos[:2] = pose[:2]
        half_yaw = pose[2] / 2
        self._qpos[3:] = (cos(half_yaw), 0.0, 0.0, sin(half_yaw))

    def _intersects_obstacle(self):
        """Check MuJoCo contacts between the robot and non-floor scene geometry."""
        mujoco.mj_fwdPosition(self._model, self._data)
        for contact in self._data.contact:
            first, second = contact.geom
            if (contact.dist < 0 and first != self._floor and second != self._floor
                    and self._robot_geoms[first] != self._robot_geoms[second]):
                return True
        return False
