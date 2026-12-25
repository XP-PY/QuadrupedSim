"""PPO runs, checkpoint recovery and deterministic D1 Max evaluation."""

import time
from importlib.metadata import version
from pathlib import Path

import numpy as np
import torch
import yaml
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.logger import configure
from stable_baselines3.common.vec_env import SubprocVecEnv

from ..tasks import GYM_TASKS as TASKS
from ..training import load_config, report, video_stream


def check_environment(config: dict) -> None:
    """Validate both framework APIs and the physical policy-step contract."""
    from gymnasium.utils.env_checker import check_env
    from stable_baselines3.common.env_checker import check_env as sb3_check

    with TASKS[config["task"]](**config["env"]) as env:
        check_env(env, skip_render_check=True)
        sb3_check(env)
        initial, _ = env.reset(seed=config["seed"])
        action = np.linspace(-0.5, 0.5, 16, dtype=np.float32)
        observed, reward, terminated, truncated, _ = env.step(action)
        np.testing.assert_allclose(env.robot.data.time, env.dt)
        np.testing.assert_array_equal(observed[-16:], action)
        # Reverse the targets so the next reset must also flush delayed commands.
        if not (terminated or truncated):
            env.step(-action)
        again, _ = env.reset(seed=config["seed"])
        np.testing.assert_array_equal(initial, again)
        repeated, reward_again, _, _, _ = env.step(action)
        np.testing.assert_allclose(observed, repeated, atol=1e-6)
        np.testing.assert_allclose(reward, reward_again, atol=1e-6)
        print(f"PASS Gymnasium, SB3 and motor reset | task={config['task']} "
              f"obs={initial.size} actions={action.size} policy_dt={env.dt:g}s")


class RolloutCheckpoints(BaseCallback):
    """Save complete PPO updates at the beginning of the next rollout."""

    def __init__(self, output: Path, interval: int):
        """Set the destination and cadence in rollouts for this run segment."""
        super().__init__()
        self.output = output
        self.interval = interval

    def _on_rollout_start(self) -> None:
        """Persist post-update optimizer state, excluding the initial policy."""
        if self.n_calls and self.n_calls % (self.interval * self.model.n_steps) == 0:
            self.model.save(self.output / f"step_{self.model.num_timesteps}.zip")

    def _on_step(self) -> bool:
        """Allow the current rollout to finish."""
        return True


def _device(name: str) -> str:
    """Keep explicit CUDA requests from silently falling back to CPU."""
    if name not in ("cpu", "cuda", "auto"):
        raise ValueError("Expected device cpu, cuda or auto.")
    if name == "cuda" and not torch.cuda.is_available():
        raise RuntimeError("CUDA requested but unavailable in this Python environment.")
    return name


def _load(path: Path, device: str) -> PPO:
    """Load a trusted project checkpoint with its embedded task settings."""
    model = PPO.load(path, device=_device(device))
    if not hasattr(model, "d1_config") or model.d1_config["task"] not in TASKS:
        raise ValueError("Expected a D1 Max checkpoint for a registered task.")
    return model


def train(
    output: Path,
    *,
    config_path: Path | None = None,
    resume: Path | None = None,
    steps: int | None = None,
    envs: int | None = None,
    device: str | None = None,
) -> None:
    """Train PPO or resume its optimizer in a new, independent run directory.

    Args:
        output: New run directory for logs, settings and checkpoints.
        config_path: YAML file for a fresh run.
        resume: Trusted PPO checkpoint with its own configuration.
        steps: Additional environment transitions across all workers.
        envs: Worker count for a fresh run.
        device: Optional CPU, CUDA or automatic backend override.
    """
    if (config_path is None) == (resume is None) or (resume and envs is not None):
        raise ValueError("Select a new configuration or resume with the saved worker count.")
    model = _load(resume, device or "auto") if resume else None
    config = model.d1_config if model else load_config(config_path)
    run = config["training"]
    if device is not None or resume:
        run["device"] = device or "auto"
    if steps is not None:
        run["total_timesteps"] = steps
    if envs is not None:
        run["n_envs"] = envs
    backend = _device(run["device"])
    count, budget = run["n_envs"], run["total_timesteps"]
    interval = run["checkpoint_rollouts"]
    if any(type(n) is not int or n <= 0 for n in (count, budget, interval)):
        raise ValueError("Worker count, step budget and checkpoint interval must be positive.")
    start = model.num_timesteps if model else 0
    seed = config["seed"] + start
    output.mkdir(parents=True, exist_ok=False)
    (output / "config.yaml").write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    env = make_vec_env(
        TASKS[config["task"]], n_envs=count, seed=seed, env_kwargs=config["env"],
        monitor_dir=str(output / "episodes"),
        vec_env_cls=SubprocVecEnv if count > 1 else None,
        vec_env_kwargs={"start_method": "spawn"} if count > 1 else None,
    )
    try:
        if model is None:
            model = PPO("MlpPolicy", env, seed=seed, device=backend, **config["ppo"])
        else:
            model.set_env(env)
            model.set_random_seed(seed)
        # SB3 includes this JSON-compatible mapping in every model archive.
        model.d1_config = config
        logger = configure(str(output), ["stdout", "csv", "tensorboard"])
        try:
            model.set_logger(logger)
            print(f"Task={config['task']} device={model.device} envs={count} "
                  f"start={start} additional_steps={budget}")
            model.learn(
                total_timesteps=budget, reset_num_timesteps=resume is None,
                callback=RolloutCheckpoints(output, interval),
            )
            logger.dump(model.num_timesteps)
            model.save(output / "model.zip")
        finally:
            logger.close()
        report(output / "run.json", {
            "task": config["task"], "device": str(model.device), "seed": seed,
            "start_steps": start, "end_steps": model.num_timesteps,
            "n_envs": count, "resume": str(resume) if resume else None,
            "versions": {k: version(k) for k in ("torch", "gymnasium", "mujoco", "stable-baselines3")},
        })
    finally:
        env.close()


def evaluate(
    checkpoint: Path,
    *,
    episodes: int,
    seed: int,
    device: str,
    output: Path | None = None,
    video: bool = False,
) -> None:
    """Run deterministic inference in fresh episodes, or play live without writing.

    Args:
        checkpoint: Trusted PPO archive produced by train.
        episodes: Number of episodes to play or measure.
        seed: Seed for the first episode. Incremented for each subsequent reset.
        device: Policy inference device.
        output: New evaluation directory. None selects interactive playback.
        video: Record all evaluation episodes in one MP4.
    """
    if episodes < 1 or (video and output is None):
        raise ValueError("Use positive episode counts and an evaluation directory for video.")
    model = _load(checkpoint, device)
    config = model.d1_config
    mode = "human" if output is None else "rgb_array" if video else None
    records = []
    with TASKS[config["task"]](**config["env"], render_mode=mode) as env:
        if output is not None:
            output.mkdir(parents=True, exist_ok=False)
        with video_stream(output / "playback.mp4" if video else None, env.dt) as stream:
            for i in range(episodes):
                obs, _ = env.reset(seed=seed + i)
                total = 0.0
                start = time.monotonic()
                while True:
                    action, _ = model.predict(obs, deterministic=True)
                    obs, reward, terminated, truncated, info = env.step(action)
                    total += reward
                    if stream is not None:
                        stream.write(env.render().tobytes())
                    if mode == "human":
                        time.sleep(max(0, start + env.steps * env.dt - time.monotonic()))
                    if terminated or truncated:
                        break
                records.append({
                    "seed": seed + i, "steps": env.steps, "return": total,
                    "terminated": terminated, "truncated": truncated,
                    "last_metrics": info,
                })
                print(f"Episode {i + 1}: steps={env.steps} return={total:.6f}")
    if output is not None:
        returns = [row["return"] for row in records]
        report(output / "evaluation.json", {
            "checkpoint": str(checkpoint), "trained_steps": model.num_timesteps,
            "task": config["task"], "device": str(model.device), "episodes": records,
            "mean_return": float(np.mean(returns)), "std_return": float(np.std(returns)),
        })
