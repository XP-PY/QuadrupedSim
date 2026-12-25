"""P1 recovery and balance with shared CPU and GPU task semantics."""

import math

import torch
from rsl_rl.env import VecEnv
from tensordict import TensorDict

from .... import ROBOT_DIR
from ....simulation.parallel import ReferencePhysics, WarpPhysics
from ....simulation.scene import D1MaxSimulation, flat_scene, visual_model
from ...environment import PolicyViewer
from .reset import InitialStates
from .rewards import gravity, reward_terms, stable


class GetupEnv(VecEnv):
    """Synchronous fixed-horizon worlds. Fallen robots can retry until timeout."""

    num_actions = 16

    def __init__(self, cfg: dict, count: int, device: str, seed: int, *,
                 training: bool, render_mode: str | None = None):
        """Create the calibrated simulation and a reproducible reset/noise stream.

        Args:
            cfg: Environment section of the getup configuration.
            count: Parallel worlds on CUDA or one native CPU world.
            device: Physics and observation device, cpu or cuda.
            seed: Initial seed for the task generator.
            training: Enable noisy observations and automatic episode resets.
            render_mode: Optional CPU viewer mode, human or rgb_array.
        """
        if device not in ("cpu", "cuda") or count < 1 or (device == "cpu" and count != 1):
            raise ValueError("Use one CPU world or a positive number of CUDA worlds.")
        if device == "cuda" and (not torch.cuda.is_available() or render_mode):
            raise ValueError("CUDA simulation requires a CUDA device and headless operation.")
        if cfg["profile"] != "full" or cfg["frame_skip"] < 1 or cfg["episode_steps"] < 1:
            raise ValueError("P1 requires full calibration and positive step counts.")
        for scale in ("leg_scale_rad", "wheel_scale_rad_s"):
            if not math.isfinite(cfg[scale]) or cfg[scale] <= 0:
                raise ValueError(f"{scale} must be finite and positive.")
        self.cfg, self.num_envs, self.device, self.training = cfg, count, device, training
        self.rng = torch.Generator(device=device).manual_seed(seed)
        self.max_episode_length = cfg["episode_steps"]
        self.episode_length_buf = torch.zeros(count, device=device, dtype=torch.long)
        model = visual_model() if render_mode else flat_scene().compile()
        self.robot = robot = D1MaxSimulation(model, profile=cfg["profile"],
                                             calibration=ROBOT_DIR / cfg["calibration"])
        self.viewer = PolicyViewer(robot, render_mode)
        self.dt = model.opt.timestep * cfg["frame_skip"]
        self.hold_steps = math.ceil(cfg["success"]["hold_s"] / self.dt)
        if not 0 < self.hold_steps <= self.max_episode_length:
            raise ValueError("The stability interval must fit within an episode.")
        self.initial = InitialStates(robot, cfg["reset"], device)
        self.lower, self.upper = self.initial.lower, self.initial.upper
        self.center = (self.upper + self.lower) * 0.5
        self.soft_range = (self.upper - self.lower) * 0.475
        self.height = float(model.key_qpos[robot.standing, 2])
        self.leg_q, self.leg_v, self.wheel_v = [
            torch.as_tensor(ids, device=device) for ids in (robot.leg_q, robot.leg_v, robot.wheel_v)
        ]
        self.stance = self.initial.home[self.leg_q]
        controls = (cfg["motion"], cfg["wheel_mode"])
        self.sim = (WarpPhysics(robot, count, *controls) if device == "cuda"
                    else ReferencePhysics(robot, *controls))
        self.last_action = torch.zeros((count, 16), device=device)
        self.previous_action = torch.zeros_like(self.last_action)
        noise = cfg["noise"]
        self.noise = self.last_action.new_tensor(
            [noise["gyro"]] * 3 + [noise["gravity"]] * 3
            + [noise["position"]] * 12 + [noise["velocity"]] * 16
        )
        if training:
            self.reset()

    def reset(self, pose: str = "mixed", seed: int | None = None) -> TensorDict:
        """Settle all worlds, then start the policy clock with empty action histories."""
        if seed is not None:
            self.rng.manual_seed(seed)
        self.dropped = self.initial.settle(self.sim, pose, self.rng)
        self.steps = 0
        self.episode_length_buf.zero_()
        self.last_action.zero_()
        self.previous_action.zero_()
        self.streak = torch.zeros_like(self.episode_length_buf)
        self.first_stable = torch.zeros_like(self.episode_length_buf)
        self.origin = self.sim.qpos[:, :2].clone()
        self.sim.start_clock()
        self.obs = self._observe()
        return self.obs

    def _observe(self) -> TensorDict:
        """Provide 50 deployable inputs and additional clean critic-only quantities."""
        q, v = self.sim.qpos, self.sim.qvel
        sensors = torch.cat((v[:, 3:6], gravity(q[:, 3:7]), q[:, self.leg_q] - self.stance,
                             v[:, self.leg_v], v[:, self.wheel_v]), dim=1).float()
        clean = torch.cat((sensors, v[:, :3], q[:, 2:3], self.sim.ctrl), dim=1).float()
        if self.training:
            sensors = sensors + torch.empty_like(sensors).uniform_(-1, 1, generator=self.rng) * self.noise
        policy = torch.cat((sensors, self.last_action), dim=1)
        return TensorDict({"policy": policy, "privileged": clean}, batch_size=[self.num_envs])

    def get_observations(self) -> TensorDict:
        """Return the observation cached at the latest reset or decision."""
        return self.obs

    def targets(self, action: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """Map normalized actions to current-angle offsets and absolute wheel speeds."""
        q = self.sim.qpos[:, self.leg_q]
        legs = (q + self.cfg["leg_scale_rad"] * action[:, :12]).clamp(self.lower, self.upper)
        return legs, self.cfg["wheel_scale_rad_s"] * action[:, 12:]

    def step(self, actions: torch.Tensor) -> tuple[TensorDict, torch.Tensor, torch.Tensor, dict]:
        """Advance one decision and reset all training worlds only at the horizon."""
        if self.steps >= self.max_episode_length:
            raise RuntimeError("Reset the completed evaluation episode before stepping.")
        action = actions.clamp(-1, 1)
        self.sim.advance(*self.targets(action), self.cfg["frame_skip"])
        self.steps += 1
        self.episode_length_buf.add_(1)
        terms = reward_terms(self, action)
        scales = self.cfg["rewards"]
        reward = sum(scales[key] * value for key, value in terms.items())
        reward = (reward * self.dt).clamp(0, 10000).float()
        self.previous_action.copy_(self.last_action)
        self.last_action.copy_(action)
        self.streak = (self.streak + 1) * stable(self)
        reached = (self.first_stable == 0) & (self.streak >= self.hold_steps)
        self.first_stable = torch.where(reached, self.steps, self.first_stable)
        done = self.episode_length_buf >= self.max_episode_length
        extras = {"time_outs": done}
        if self.training and self.steps == self.max_episode_length:
            extras["log"] = {
                "Getup/ever_stable": (self.first_stable > 0).float().mean(),
                "Getup/final_stable": (self.streak >= self.hold_steps).float().mean(),
                "Getup/drop_fraction": self.dropped.float().mean(),
            }
            self.reset()
        else:
            self.obs = self._observe()
        return self.obs, reward, done, extras
