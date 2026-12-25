"""Gymnasium interface to the D1 Max floating-base simulation."""

from abc import ABC, abstractmethod

import gymnasium as gym
import mujoco as mj
import numpy as np

from ..simulation.scene import D1MaxSimulation, flat_scene, visual_model


class D1MaxEnv(gym.Env, ABC):
    """Run one task with normalized actions and joint-side Sim2Motor targets.

    Tasks may prepend commands to the shared proprioceptive observations by
    setting command_size and updating command in reset_task and outcome.
    """

    metadata = {"render_modes": ["rgb_array", "human"]}
    command_size = 0

    def __init__(
        self,
        *,
        profile: str,
        frame_skip: int,
        episode_steps: int,
        leg_scale_rad: float,
        wheel_scale_rad_s: float,
        wheel_mode: str,
        motion: str,
        render_mode: str | None = None,
    ):
        """Create independent physics, controller histories and Gymnasium spaces.

        Args:
            profile: Calibrated or original whole-body actuator profile.
            frame_skip: Physics steps per policy decision.
            episode_steps: Maximum policy decisions per episode.
            leg_scale_rad: Angular excursion around the inward-facing stance.
            wheel_scale_rad_s: Absolute wheel target speed at unit action.
            wheel_mode: Wheel gain and feedforward selection.
            motion: Leg gain selection, independent of the reset pose.
            render_mode: None for training, human for playback or rgb_array for video.
        """
        super().__init__()
        if render_mode is not None and render_mode not in self.metadata["render_modes"]:
            raise ValueError(f"Unsupported render mode: {render_mode}")
        if any(type(n) is not int or n <= 0 for n in (frame_skip, episode_steps)):
            raise ValueError("frame_skip and episode_steps must be positive integers.")
        if not all(np.isfinite(x) and x > 0 for x in (leg_scale_rad, wheel_scale_rad_s)):
            raise ValueError("Action scales must be positive and finite.")
        model = visual_model() if render_mode else flat_scene().compile()
        self.robot = D1MaxSimulation(model, profile=profile)
        motors = self.robot.motors
        if wheel_mode not in motors.wheel_modes or motion not in motors.motion_gains:
            raise ValueError("Unknown wheel_mode or motion gain selection.")
        self.motion, self.wheel_mode = motion, wheel_mode
        self.frame_skip, self.episode_steps = frame_skip, episode_steps
        self.dt = frame_skip * model.opt.timestep
        self.leg_scale_rad, self.wheel_scale_rad_s = leg_scale_rad, wheel_scale_rad_s
        self.render_mode = render_mode
        self.metadata = dict(self.metadata, render_fps=round(1 / self.dt))
        self.viewer = PolicyViewer(self.robot, render_mode)
        self.command = np.zeros(self.command_size, dtype=np.float32)
        self.last_action = np.zeros(16, dtype=np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (16,), np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (50 + self.command_size,), np.float32)
        self.steps = 0
        self._needs_reset = True

    def reset_task(self, options: dict) -> None:
        """Initialize task state after physical reset using self.np_random if needed."""

    @abstractmethod
    def outcome(self, action: np.ndarray) -> tuple[float, bool, dict]:
        """Return reward, task termination and metrics after a physical transition.

        The previous action remains in last_action until this method returns.
        Update command here if the next observation requires a new command.
        Return JSON-compatible metrics for the evaluation report.
        """

    def _observation(self) -> np.ndarray:
        """Read current body-frame IMU quantities, joints and normalized action."""
        robot = self.robot
        data = robot.data
        # MuJoCo free joint rotation rates are local. The last row of the
        # body-to-world rotation projects the world Z axis into the base.
        values = np.concatenate((
            self.command,
            data.joint("floating_base").qvel[3:],
            -robot.base.xmat[6:9],
            data.qpos[robot.leg_q] - robot.stance,
            data.qvel[robot.leg_v],
            data.qvel[robot.wheel_v],
            self.last_action,
        )).astype(np.float32)
        if not np.isfinite(values).all():
            raise FloatingPointError("Non-finite D1 Max observation.")
        return values

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        """Reset physics, delayed commands, episode bookkeeping and task state."""
        super().reset(seed=seed)
        self.robot.reset()
        self.steps = 0
        self.command.fill(0)
        self.last_action.fill(0)
        self.reset_task(options or {})
        mj.mj_forward(self.robot.model, self.robot.data)
        self._needs_reset = False
        if self.render_mode == "human":
            self.render()
        return self._observation(), {}

    def step(self, action: np.ndarray):
        """Hold targets for one decision and recompute torque at every physics step."""
        if self._needs_reset:
            raise gym.error.ResetNeeded("Call reset before starting a new episode.")
        action = np.asarray(action, dtype=np.float32)
        if not self.action_space.contains(action):
            raise ValueError("Expected 16 finite normalized actions in [-1, 1].")
        robot = self.robot
        legs = np.clip(robot.stance + action[:12] * self.leg_scale_rad, *robot.leg_limits)
        wheels = action[12:] * self.wheel_scale_rad_s
        for _ in range(self.frame_skip):
            robot.motors.apply(robot.data, legs, wheels, wheel_mode=self.wheel_mode, motion=self.motion)
            mj.mj_step(robot.model, robot.data)
        # mj_step leaves body poses at the beginning of the last integration step.
        mj.mj_forward(robot.model, robot.data)
        if robot.data.warning.number.any():
            raise FloatingPointError("MuJoCo reported a simulation warning.")
        self.steps += 1
        reward, terminated, info = self.outcome(action)
        if not np.isfinite(reward):
            raise FloatingPointError("Non-finite reward.")
        self.last_action[:] = action
        truncated = self.steps >= self.episode_steps and not terminated
        self._needs_reset = terminated or truncated
        if self.render_mode == "human":
            self.render()
        return self._observation(), float(reward), bool(terminated), bool(truncated), info

    def render(self):
        """Display or return the current policy frame."""
        return self.viewer.render()

    def close(self) -> None:
        """Release the environment's viewer."""
        self.viewer.close()


class PolicyViewer:
    """Render a CPU simulation for either policy backend."""

    def __init__(self, robot: D1MaxSimulation, render_mode: str | None):
        """Share the simulation data and allocate OpenGL resources lazily."""
        self.robot = robot
        self.render_mode = render_mode
        self._renderer = None
        self._viewer = None
        self._camera = mj.MjvCamera()
        self._camera.distance, self._camera.elevation, self._camera.azimuth = 2.15, -24, 120

    def render(self):
        """Follow the base in a synchronous Gymnasium window or return an RGB frame."""
        robot = self.robot
        # Center the frame between the body and wheels on the flat scene.
        self._camera.lookat[:] = robot.base.xpos
        self._camera.lookat[2] *= 0.65
        if self.render_mode == "human":
            import glfw
            from gymnasium.envs.mujoco.mujoco_rendering import WindowViewer

            if self._viewer is None:
                if not glfw.init():
                    raise RuntimeError("Playback requires a graphical desktop. Use eval --video instead.")
                self._viewer = WindowViewer(robot.model, robot.data, width=960, height=540)
                self._viewer.cam = self._camera
                glfw.set_window_title(self._viewer.window, "D1 Max | Policy playback")
            if glfw.window_should_close(self._viewer.window):
                raise KeyboardInterrupt
            self._viewer.render()
        elif self.render_mode == "rgb_array":
            if self._renderer is None:
                self._renderer = mj.Renderer(robot.model, height=360, width=640)
            self._renderer.update_scene(robot.data, camera=self._camera)
            return self._renderer.render()

    def close(self) -> None:
        """Release any OpenGL resources owned by this environment."""
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
        if self._viewer is not None:
            self._viewer.close()
            self._viewer = None
