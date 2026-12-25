"""Torch implementation of the Go1Getup reward design for a wheeled D1 Max.

Reference: google-deepmind/mujoco_playground, RSS 2025 Go1 Getup (Apache-2.0).
The D1 uses base height and excludes continuous wheel angles from leg penalties.
The smooth configuration also penalizes excess wheel speed during the rise.
"""

import math

import torch


def gravity(quat: torch.Tensor) -> torch.Tensor:
    """Project world down into each body using MuJoCo's wxyz orientation."""
    w, x, y, z = quat.unbind(1)
    return torch.stack((2 * (w*y - x*z), -2 * (y*z + w*x), 2 * (x*x + y*y) - 1), dim=1)


def reward_terms(env, action: torch.Tensor) -> dict[str, torch.Tensor]:
    """Compute per-world terms, preserving baseline behavior for older checkpoints."""
    sim = env.sim
    q = sim.qpos[:, env.leg_q]
    height = sim.qpos[:, 2].clamp(max=env.height)
    error = (2 + 2 * gravity(sim.qpos[:, 3:7])[:, 2]).clamp_min(0)
    upright = error < 0.01
    raised = upright & (height > env.height - 0.025)
    excess = (q - env.center).abs() - env.soft_range
    first = action - env.last_action
    second = first - env.last_action + env.previous_action
    options = env.cfg.get("reward_options", {})
    leg_limit = options.get("leg_speed_threshold_rad_s", 2 * math.pi)
    wheel_limit = options.get("rising_wheel_speed_threshold_rad_s")
    wheel_speed = sim.qvel[:, env.wheel_v]
    wheel_cost = raised * wheel_speed.square().sum(1)
    if wheel_limit is not None:
        rising_cost = (wheel_speed.abs() - wheel_limit).clamp_min(0).square().sum(1)
        wheel_cost = torch.where(raised, wheel_cost, rising_cost)

    scales = options.get("stand_still_velocity")
    if scales is None:
        still_error = action.square().sum(1)
    else:
        # A stationary body can require nonzero leg targets to support its load.
        linear = sim.qvel[:, :3] / scales["linear_scale_m_s"]
        angular = sim.qvel[:, 3:6] / scales["angular_scale_rad_s"]
        still_error = linear.square().sum(1) + angular.square().sum(1)
    return {
        "orientation": torch.exp(-2 * error),
        "height": torch.expm1(height),
        "posture": upright * torch.exp(-0.5 * (q - env.stance).square().sum(1)),
        "stand_still": raised * torch.exp(-0.5 * still_error),
        "action_rate": (first.square() + second.square()).sum(1),
        "torques": sim.ctrl.norm(dim=1) + sim.ctrl.abs().sum(1),
        "joint_limits": excess.clamp_min(0).sum(1),
        "leg_acc": sim.qacc[:, env.leg_v].square().sum(1),
        "leg_speed": (sim.qvel[:, env.leg_v].abs() - leg_limit).clamp_min(0).square().sum(1),
        "wheel_speed": wheel_cost,
    }


def stable(env) -> torch.Tensor:
    """Test height, inclination, motion, wheel speeds and inward posture simultaneously."""
    cfg, sim = env.cfg["success"], env.sim
    down = gravity(sim.qpos[:, 3:7])
    return (
        (sim.qpos[:, 2] >= cfg["min_height_m"])
        & (-down[:, 2] >= math.cos(math.radians(cfg["max_tilt_deg"])))
        & (sim.qvel[:, 3:6].norm(dim=1) <= cfg["max_gyro_rad_s"])
        & (sim.qvel[:, :3].norm(dim=1) <= cfg["max_base_speed_m_s"])
        & (sim.qvel[:, env.wheel_v].abs().amax(1) <= cfg["max_wheel_rad_s"])
        & ((sim.qpos[:, env.leg_q] - env.stance).square().mean(1) <= cfg["max_leg_rms_rad"]**2)
    )
