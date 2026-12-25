"""Initial states for D1 Max recovery, following Playground's Go1Getup mixture."""

import mujoco as mj
import numpy as np
import torch

from ....simulation.scene import D1MaxSimulation


class InitialStates:
    """Sample full-body drops and inward standing starts, with a recorded test pose."""

    def __init__(self, robot: D1MaxSimulation, cfg: dict, device: str):
        """Prepare the model-specific joint bounds and collision support geometry."""
        self.cfg = cfg
        self.device = device
        model = robot.model
        self.home = torch.tensor(model.key_qpos[robot.standing], dtype=torch.float32, device=device)
        self.legs = torch.as_tensor(robot.leg_q, device=device)
        self.lower, self.upper = self.home.new_tensor(robot.leg_limits)
        self.lying = self.home.new_tensor(cfg["lying_rad"])
        self.steps = round(cfg["settle_s"] / model.opt.timestep)
        if not 0 <= cfg["drop_probability"] <= 1 or self.steps < 1 or cfg["drop_height_m"] <= 0:
            raise ValueError("Invalid drop probability, height or settling time.")
        if self.lying.shape != (12,) or not ((self.lying >= self.lower) & (self.lying <= self.upper)).all():
            raise ValueError("The recorded lying pose must fit the 12 leg joint limits.")
        self.nv = model.nv
        self.shapes = {}
        for kind in (mj.mjtGeom.mjGEOM_BOX, mj.mjtGeom.mjGEOM_CAPSULE, mj.mjtGeom.mjGEOM_CYLINDER):
            ids = np.flatnonzero((model.geom_type == kind) & (model.geom_contype != 0))
            self.shapes[kind] = (torch.as_tensor(ids, device=device), self.home.new_tensor(model.geom_size[ids]))

    def floor_clearance(self, sim) -> torch.Tensor:
        """Find the lowest collision point, including the base, tilted rims and legs."""
        bottoms = []
        for kind, (ids, size) in self.shapes.items():
            axes = sim.geom_axes[:, ids].abs()
            if kind == mj.mjtGeom.mjGEOM_BOX:
                extent = (axes * size).sum(-1)
            else:
                tilt = axes[:, :, 2]
                radius = size[:, 0]
                if kind == mj.mjtGeom.mjGEOM_CYLINDER:
                    radius = radius * (1 - tilt.square()).clamp_min(0).sqrt()
                extent = radius + tilt * size[:, 1]
            bottoms.append(sim.geom_z[:, ids] - extent)
        return torch.cat(bottoms, dim=1).amin(dim=1)

    def settle(self, sim, pose: str, rng: torch.Generator) -> torch.Tensor:
        """Hold the sampled angles for 0.5 s before the first decision by default.

        Returns:
            A Boolean mask identifying worlds initialized by random drops.
        """
        if pose not in ("mixed", "standing", "drop", "lying"):
            raise ValueError(f"Unsupported initial pose: {pose}")
        cfg, n = self.cfg, sim.qpos.shape[0]
        p = cfg["drop_probability"] if pose == "mixed" else float(pose == "drop")
        drop = torch.rand(n, device=self.device, generator=rng) < p
        q = self.home.repeat(n, 1)
        v = q.new_zeros(n, self.nv)
        if pose == "lying":
            q[:, self.legs] = self.lying
        else:
            quat = torch.randn((n, 4), device=self.device, generator=rng)
            q[:, 3:7] = torch.where(drop[:, None], torch.nn.functional.normalize(quat), q[:, 3:7])
            u = torch.rand((n, 12), device=self.device, generator=rng)
            q[:, self.legs] = torch.where(drop[:, None], torch.lerp(self.lower, self.upper, u), q[:, self.legs])
            v[:, :6].uniform_(-cfg["root_velocity"], cfg["root_velocity"], generator=rng)
        sim.reset(q, v)
        # A Go1-sized drop height can put a D1 wheel below the plane. Raise
        # only those drops that need more room. The lying case starts at rest.
        floor = sim.qpos[:, 2] - self.floor_clearance(sim)
        height = torch.maximum(floor + 0.005, floor.new_tensor(cfg["drop_height_m"]))
        sim.qpos[:, 2] = torch.where(drop, height, floor)
        sim.advance(q[:, self.legs], q.new_zeros(n, 4), self.steps)
        return drop
