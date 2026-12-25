"""D1 Max PPO training, checkpoint provenance and native MuJoCo evaluation."""

import copy
import hashlib
import math
import shutil
import subprocess
import time
from importlib.metadata import version
from pathlib import Path

import mujoco as mj
import numpy as np
import torch
import yaml
from rsl_rl.runners import OnPolicyRunner

from ... import ROBOT_DIR, ROOT
from ...simulation.parallel import TorchActuators
from ..tasks.getup.env import GetupEnv
from ..tasks.getup.rewards import gravity
from ..training import load_config, report, video_stream


def _hash(path: Path) -> str:
    """Fingerprint an input independently of local paths or Git availability."""
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _inputs(config: dict) -> dict:
    """Record the exact calibration and physics sources for training and replay."""
    return {name: _hash(ROBOT_DIR / name) for name in
            ("scene.xml", "robot.xml", config["env"]["calibration"])}


def _checkpoint(path: Path) -> dict:
    """Read a project checkpoint on the host and validate the physical model."""
    state = torch.load(path, weights_only=True, map_location="cpu")
    meta = state.get("infos") or {}
    if meta.get("config", {}).get("task") != "getup":
        raise ValueError("Expected a D1 Max getup checkpoint.")
    if meta["inputs"] != _inputs(meta["config"]):
        raise ValueError("The scene, robot or actuator calibration differs from the checkpoint.")
    return state


class GetupRunner(OnPolicyRunner):
    """Keep the RSL-RL optimizer and both observation normalizers in each checkpoint."""

    def __init__(self, env: GetupEnv, config: dict, output: Path | None = None):
        """Use the native logger while keeping checkpoints separate from events."""
        self.config, self.output = config, output
        self.inputs = _inputs(config)
        ppo = copy.deepcopy(config["ppo"])
        # RSL-RL schedules saves on zero-based iterations. Filter by completed
        # updates here so update_50.pt contains exactly 50 optimizer updates.
        ppo["save_interval"] = 1
        self.interval = config["training"]["checkpoint_rollouts"]
        self.final_update = None
        super().__init__(env, ppo, str(output / "tensorboard") if output else None, env.device)

    def save(self, path: str, infos: dict | None = None) -> None:
        """Save completed updates with physical model identity and policy settings."""
        updates = self.current_learning_iteration + 1
        if updates % self.interval and updates != self.final_update:
            return
        filename = f"update_{updates}.pt"
        dest = self.output / "checkpoints" / filename
        super().save(str(dest), {"config": self.config, "inputs": self.inputs,
                                 "steps": updates * self.env.num_envs * self.cfg["num_steps_per_env"]})


def train(output: Path, *, config_path: Path | None = None, resume: Path | None = None,
          init_checkpoint: Path | None = None, steps: int | None = None,
          envs: int | None = None, device: str | None = None) -> None:
    """Start a fresh run, initialize compatible weights or resume a completed update."""
    parent = resume or init_checkpoint
    state = _checkpoint(parent) if parent else None
    config = copy.deepcopy(state["infos"]["config"]) if resume else load_config(config_path)
    run = config["training"]
    if envs is not None:
        run["n_envs"] = envs
    if steps is not None:
        run["total_timesteps"] = steps
    if device:
        run["device"] = device
    count, budget, rollout = run["n_envs"], run["total_timesteps"], config["ppo"]["num_steps_per_env"]
    if any(type(n) is not int or n <= 0 for n in (count, budget, rollout, run["checkpoint_rollouts"])):
        raise ValueError("Environment count, training budget and intervals must be positive integers.")
    batch = count * rollout
    if batch % config["ppo"]["algorithm"]["num_mini_batches"]:
        raise ValueError("The rollout size must be divisible by the PPO minibatch count.")
    if init_checkpoint:
        old = state["infos"]["config"]["env"]
        for field in ("leg_scale_rad", "wheel_scale_rad_s", "frame_skip", "motion", "wheel_mode"):
            if old[field] != config["env"][field]:
                raise ValueError(f"Initial policy has an incompatible {field}.")
    start = state["iter"] + 1 if resume else 0
    updates = math.ceil(budget / batch)
    seed = config["seed"] + start * batch
    torch.manual_seed(seed)
    np.random.seed(seed % 2**32)
    env = GetupEnv(config["env"], count, run["device"], seed, training=True)
    output.mkdir(parents=True, exist_ok=False)
    (output / "checkpoints").mkdir()
    (output / "config.yaml").write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    runner = GetupRunner(env, config, output)
    if state:
        runner.alg.load(state, None if resume else {"actor": True, "critic": True}, strict=True)
        runner.current_learning_iteration = start
    git = None
    if (ROOT / ".git").exists() and shutil.which("git"):
        git = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True)
    sources = {str(path.relative_to(ROOT)): _hash(path) for part in ("rl", "simulation")
               for path in sorted((ROOT / "src/rl_locomotion" / part).rglob("*.py"))}
    meta = {
        "task": config["task"], "seed": seed, "device": env.device, "n_envs": count,
        "git": git.stdout.strip() if git and git.returncode == 0 else None,
        "sources": sources, "inputs": runner.inputs,
        "versions": {key: version(key) for key in ("torch", "mujoco", "mujoco-warp", "warp-lang",
                                                  "rsl-rl-lib", "tensordict")},
        "parent": str(parent) if parent else None, "resume": bool(resume), "start_steps": start * batch,
    }
    print(f"Task=getup device={env.device} envs={count} updates={updates} output={output}")
    runner.final_update = start + updates
    runner.learn(updates)
    final = output / "checkpoints" / f"update_{start + updates}.pt"
    report(output / "run.json", {**meta, "end_steps": (start + updates) * batch,
                                  "checkpoint": str(final.relative_to(output))})
    print(f"Final checkpoint: {final}")


def check_environment(config: dict) -> None:
    """Check the batched torque path against 16 scalar kernels and a real policy step."""
    cfg = config["env"]
    device = config["training"]["device"]
    count = 16 if device == "cuda" else 1
    env = GetupEnv(cfg, count, device, config["seed"], training=False)
    robot, motors = env.robot, env.robot.motors
    drive = TorchActuators(motors, count, device, cfg["motion"], cfg["wheel_mode"])
    rng = np.random.default_rng(config["seed"])
    error = 0.0
    for _ in range(2):
        motors.reset()
        drive.reset()
        for i in range(22):
            robot.data.qpos[robot.leg_q] = robot.stance + rng.uniform(-0.3, 0.3, 12)
            robot.data.qvel[:] = rng.uniform(-7, 7, robot.model.nv)
            if i % 5 == 0:
                legs = robot.stance + rng.uniform(-2, 2, 12)
                wheels = rng.uniform(-6, 6, 4)
                drive.set_targets(drive.position.new_tensor(legs), drive.velocity.new_tensor(wheels))
            expected = motors.apply(robot.data, legs, wheels, motion=cfg["motion"], wheel_mode=cfg["wheel_mode"])
            ctrl = torch.zeros_like(drive.position)
            drive.step(ctrl.new_tensor(robot.data.qpos).expand(count, -1),
                       ctrl.new_tensor(robot.data.qvel).expand(count, -1), ctrl)
            actual = ctrl[:, drive.cids].cpu().numpy()
            np.testing.assert_allclose(actual, np.broadcast_to(expected, actual.shape), atol=1e-4, rtol=0)
            error = max(error, float(np.max(np.abs(actual - expected))))
    action = torch.linspace(-0.5, 0.5, 16, device=device).expand(count, -1)
    for pose in ("standing", "lying", "drop"):
        initial = env.reset(pose, config["seed"])
        obs, reward, done, _ = env.step(action)
        if obs["policy"].shape != (count, 50) or done.any() or not torch.isfinite(reward).all():
            raise RuntimeError("Invalid first transition.")
        for value in obs.values():
            if not torch.isfinite(value).all():
                raise FloatingPointError(f"Non-finite observation after {pose} reset.")
        elapsed = env.sim.time.cpu().numpy() if device == "cuda" else robot.data.time
        np.testing.assert_allclose(elapsed, env.dt, atol=1e-7)
        torch.testing.assert_close(obs["policy"][:, -16:], action)
        if pose == "lying":
            repeated = env.reset(pose, config["seed"])
            torch.testing.assert_close(initial["policy"], repeated["policy"], atol=1e-3, rtol=1e-3)
    print(f"PASS getup | device={device} worlds={count} obs=50 actions=16 "
          f"policy_dt={env.dt:g}s motor_max_error={error:.3g}Nm")


def _inference(checkpoint: Path, mode: str | None = None) -> tuple[GetupEnv, GetupRunner, int]:
    """Load the actor with its running statistics into a native MuJoCo world."""
    state = _checkpoint(checkpoint)
    config = state["infos"]["config"]
    env = GetupEnv(config["env"], 1, "cpu", config["seed"], training=False, render_mode=mode)
    env.reset("lying")
    runner = GetupRunner(env, config)
    runner.alg.load(state, {"actor": True}, strict=True)
    return env, runner, state["infos"]["steps"]


@torch.inference_mode()
def evaluate(checkpoint: Path, *, episodes: int, seed: int, device: str,
             output: Path | None = None, video: bool = False, pose: str = "suite") -> None:
    """Measure deterministic control on CPU physics or play it in a desktop viewer."""
    if episodes < 1 or (video and output is None):
        raise ValueError("Use positive episode counts and an evaluation directory for video.")
    mode = "human" if output is None else "rgb_array" if video else None
    env, runner, steps = _inference(checkpoint, mode)
    device = "cpu" if device == "auto" else device
    policy = runner.get_inference_policy(device)
    records = []
    if output:
        output.mkdir(parents=True, exist_ok=False)
    try:
        with video_stream(output / "playback.mp4" if video else None, env.dt) as stream:
            for i in range(episodes):
                initial = ("lying", "standing", "drop")[i % 3] if pose == "suite" else pose
                obs = env.reset(initial, seed + i)
                if initial == "mixed":
                    initial = "drop" if env.dropped.item() else "standing"
                start = time.monotonic()
                total, tilt, drift, peak = 0.0, 0.0, 0.0, 0.0
                fell = False
                while env.steps < env.max_episode_length:
                    actions = policy(obs.to(device)).cpu()
                    obs, reward, _, _ = env.step(actions)
                    if not torch.isfinite(obs["policy"]).all() or not torch.isfinite(reward).all():
                        raise FloatingPointError("Non-finite evaluation transition.")
                    total += reward.item()
                    q = env.sim.qpos
                    angle = math.degrees(math.acos(float(-gravity(q[:, 3:7])[0, 2].clamp(-1, 1))))
                    tilt = max(tilt, angle)
                    drift = max(drift, float((q[:, :2] - env.origin).norm()))
                    peak = max(peak, float(q[0, 2]))
                    if env.first_stable.item() and (angle > 45 or q[0, 2] < 0.3):
                        fell = True
                    if mode:
                        mj.mj_forward(env.robot.model, env.robot.data)
                        frame = env.viewer.render()
                        if stream:
                            stream.write(frame.tobytes())
                        else:
                            time.sleep(max(0, start + env.steps * env.dt - time.monotonic()))
                first = env.first_stable.item()
                success = bool(env.streak.item() >= env.hold_steps and not fell)
                records.append({
                    "pose": initial, "seed": seed + i, "return": total, "steps": env.steps,
                    "success": success, "first_stable_s": first * env.dt if first else None,
                    "fell_after_standing": fell, "max_tilt_deg": tilt, "max_drift_m": drift,
                    "peak_height_m": peak, "final_height_m": float(q[0, 2]),
                })
                print(f"Episode {i + 1}: pose={initial} success={success} return={total:.4f}")
    finally:
        env.viewer.close()
    if output:
        summary = {}
        for name in sorted({r["pose"] for r in records}):
            group = [r for r in records if r["pose"] == name]
            summary[name] = {"episodes": len(group), "successes": sum(r["success"] for r in group),
                             "success_rate": float(np.mean([r["success"] for r in group]))}
        report(output / "evaluation.json", {
            "checkpoint": str(checkpoint), "trained_steps": steps, "task": "getup",
            "physics": "mujoco", "device": device, "episodes": records, "by_pose": summary,
        })


@torch.inference_mode()
def export(checkpoint: Path, output: Path) -> None:
    """Export the deterministic actor with normalization and clipping and check parity."""
    import onnx
    from onnx.reference import ReferenceEvaluator

    env, runner, steps = _inference(checkpoint)
    actor = runner.get_inference_policy("cpu")
    model = torch.nn.Sequential(actor.as_onnx(), torch.nn.Hardtanh()).eval()
    output.mkdir(parents=True, exist_ok=False)
    path = output / "policy.onnx"
    sample = env.get_observations()["policy"]
    torch.onnx.export(model, (sample,), str(path), input_names=["obs"], output_names=["actions"],
                      opset_version=17, dynamo=False)
    onnx.checker.check_model(str(path))
    reference = ReferenceEvaluator(str(path))
    for pose in ("lying", "standing", "drop"):
        obs = env.reset(pose, 10000)
        expected = actor(obs).clamp(-1, 1).numpy()
        actual, = reference.run(None, {"obs": obs["policy"].numpy()})
        np.testing.assert_allclose(actual, expected, atol=1e-5, rtol=1e-5)
    motors = env.robot.motors
    report(output / "policy.json", {
        "task": "getup", "trained_steps": steps, "inputs": runner.inputs, "policy_dt_s": env.dt,
        "observation": ["gyro_body[3]", "gravity_body[3]", "leg_q_minus_stance[12]",
                        "leg_dq[12]", "wheel_dq[4]", "last_clipped_action[16]"],
        "joint_order": [env.robot.model.joint(int(env.robot.model.dof_jntid[i])).name
                        for i in (*env.robot.leg_v, *env.robot.wheel_v)],
        "stance_rad": env.stance.tolist(), "limits_rad": env.robot.leg_limits.tolist(),
        "leg_reference": "current_mjcf_angle", "leg_scale_rad": env.cfg["leg_scale_rad"],
        "wheel_scale_rad_s": env.cfg["wheel_scale_rad_s"], "calibration": env.cfg["calibration"],
        "motion": env.cfg["motion"], "wheel_mode": env.cfg["wheel_mode"], "profile": motors.profile,
    })
    print(f"PASS ONNX actor parity | {path}")
