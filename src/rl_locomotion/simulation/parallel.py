"""Batched Sim2Motor and MuJoCo Warp physics with a scalar MuJoCo reference."""

from dataclasses import replace

import mujoco as mj
import torch

from ._sim2motor.layered import ActuatorKernel, TorchOps
from .actuators import D1MaxActuators
from .scene import D1MaxSimulation


class TorchActuators:
    """Vectorize the bundled torque kernel over worlds and all 16 hardware axes."""

    def __init__(self, motors: D1MaxActuators, count: int, device: str, motion: str, wheel_mode: str):
        """Expand the calibrated scalar controllers into fixed-gain Torch parameters."""
        axes = [kernel.spec.controller for kernel in motors._kernels]
        if any(c.stall_torque for c in axes):
            raise ValueError("The batched D1 controller expects constant torque limits.")
        base = motors._kernels[0].spec
        ctrl = replace(base.controller, max_delay_steps=max(c.delay_steps for c in axes),
                       response_time=max(c.response_time for c in axes))
        zeros = torch.zeros((count, 16), device=device)
        self.kernel = ActuatorKernel(replace(base, controller=ctrl), template=zeros, ops=TorchOps())
        params = self.kernel.parameters
        for field in ("kp", "kd", "delay_steps", "response_time", "effort_limit"):
            params["controller." + field] = zeros.new_tensor([getattr(c, field) for c in axes])
        # Zero response time means exact, immediate tracking on that axis.
        params["controller.response_time"].clamp_(min=torch.finfo(zeros.dtype).tiny)
        mode = motors.wheel_modes[wheel_mode]
        self.ff = mode["ff_per_rad_s"]
        self.dt = motors.model.opt.timestep
        self.legs, self.wheels, self.qids, self.vids, self.cids = [
            torch.as_tensor(x, device=device, dtype=torch.long) for x in
            (motors.legs, motors.wheels, motors.qpos_ids, motors.dof_ids, motors.ctrl_ids)
        ]
        gains = [motors.motion_gains[motion][motors.groups[i]] for i in motors.legs]
        for field in ("kp", "kd"):
            params["controller." + field][self.legs] = zeros.new_tensor([g[field] for g in gains])
        params["controller.kd"][self.wheels] = mode["kd"]
        self.position, self.velocity = zeros.clone(), zeros.clone()
        # The upstream kernel rebinds these tensors on step. Preserve their
        # addresses so CUDA graph replay always reads the previous step.
        self.effort = zeros.clone()
        self.history = [tuple(zeros.clone() for _ in range(3)) for _ in range(ctrl.max_delay_steps + 1)]
        self.fresh = torch.ones_like(zeros, dtype=torch.bool)

    def reset(self) -> None:
        """Clear torque response and prime every delay tap with the next command."""
        self.effort.zero_()
        self.fresh.fill_(True)

    def set_targets(self, legs: torch.Tensor, wheels: torch.Tensor) -> None:
        """Hold 12 absolute angles and four speeds until the next decision."""
        self.position[:, self.legs] = legs
        self.velocity[:, self.wheels] = wheels

    def step(self, qpos: torch.Tensor, qvel: torch.Tensor, ctrl: torch.Tensor) -> None:
        """Advance the motor state once, writing torques in MuJoCo order."""
        kernel = self.kernel
        kernel.filtered_effort, kernel.history, kernel.fresh = self.effort, self.history, self.fresh
        commands = (self.position, self.velocity, self.velocity * self.ff)
        result = kernel.step(commands, qpos[:, self.qids], qvel[:, self.vids], self.dt)
        self.effort.copy_(result["effort"])
        self.fresh.zero_()
        for old, new in zip(self.history, kernel.history, strict=True):
            for dst, src in zip(old, new, strict=True):
                dst.copy_(src)
        ctrl[:, self.cids] = self.effort


class WarpPhysics:
    """Synchronous worlds sharing one calibrated MJCF and a captured physics step."""

    def __init__(self, robot: D1MaxSimulation, count: int, motion: str, wheel_mode: str):
        """Compile the Warp model and capture the motor and physics operations together."""
        import warp as wp
        import mujoco_warp as mjw

        wp.config.log_level = wp.LOG_WARNING
        wp.init()
        wp.set_device(f"cuda:{torch.cuda.current_device()}")
        self.drive = TorchActuators(robot.motors, count, "cuda", motion, wheel_mode)
        self.stream = wp.stream_from_torch(torch.cuda.current_stream())
        with wp.ScopedStream(self.stream):
            self.model = mjw.put_model(robot.model)
            self.data = mjw.make_data(robot.model, nworld=count, nconmax=48, njmax=256)
            self.qpos, self.qvel, self.ctrl, self.qacc = [
                wp.to_torch(a) for a in (self.data.qpos, self.data.qvel, self.data.ctrl, self.data.qacc)
            ]
            self.time = wp.to_torch(self.data.time)
            self.geom_z = wp.to_torch(self.data.geom_xpos)[:, :, 2]
            self.geom_axes = wp.to_torch(self.data.geom_xmat)[:, :, 2, :]
        stream = torch.cuda.Stream()
        stream.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(stream), wp.ScopedStream(wp.stream_from_torch(stream)):
            self._step()
            self.graph = torch.cuda.CUDAGraph()
            with torch.cuda.graph(self.graph, stream=stream):
                with wp.ScopedCapture(external=True, force_module_load=False):
                    self._step()
        torch.cuda.current_stream().wait_stream(stream)

    def _step(self) -> None:
        """Execute a single physics step on the active shared CUDA stream."""
        import mujoco_warp as mjw

        self.drive.step(self.qpos, self.qvel, self.ctrl)
        mjw.step(self.model, self.data)

    def reset(self, qpos: torch.Tensor, qvel: torch.Tensor) -> None:
        """Reset all worlds together and update geometry for initial floor placement."""
        import warp as wp
        import mujoco_warp as mjw

        with wp.ScopedStream(self.stream):
            mjw.reset_data(self.model, self.data)
            self.drive.reset()
            self.qpos.copy_(qpos)
            self.qvel.copy_(qvel)
            mjw.fwd_kinematics(self.model, self.data)

    def start_clock(self) -> None:
        """Start policy time at zero after initial settlement."""
        self.time.zero_()

    def advance(self, legs: torch.Tensor, wheels: torch.Tensor, steps: int) -> None:
        """Recompute all torques at each substep of a fixed target interval."""
        self.drive.set_targets(legs, wheels)
        for _ in range(steps):
            self.graph.replay()


class ReferencePhysics:
    """Expose the existing scalar MuJoCo simulation with one batch dimension."""

    def __init__(self, robot: D1MaxSimulation, motion: str, wheel_mode: str):
        """Bind zero-copy CPU state views for shared policy and reward code."""
        self.robot, self.motion, self.wheel_mode = robot, motion, wheel_mode
        d = robot.data
        self.qpos, self.qvel, self.ctrl, self.qacc = [
            torch.from_numpy(x).unsqueeze(0) for x in (d.qpos, d.qvel, d.ctrl, d.qacc)
        ]
        self.geom_z = torch.from_numpy(d.geom_xpos[None, :, 2])
        self.geom_axes = torch.from_numpy(d.geom_xmat[None, :, 6:9])

    def reset(self, qpos: torch.Tensor, qvel: torch.Tensor) -> None:
        """Restore a single pose and refresh collision geometry before settling."""
        self.robot.reset()
        self.qpos.copy_(qpos)
        self.qvel.copy_(qvel)
        mj.mj_forward(self.robot.model, self.robot.data)

    def start_clock(self) -> None:
        """Start policy time at zero after initial settlement."""
        self.robot.data.time = 0.0

    def advance(self, legs: torch.Tensor, wheels: torch.Tensor, steps: int) -> None:
        """Apply the scalar reference motors and advance the native integrator."""
        robot = self.robot
        q, dq = legs[0].numpy(), wheels[0].numpy()
        for _ in range(steps):
            robot.motors.apply(robot.data, q, dq, wheel_mode=self.wheel_mode, motion=self.motion)
            mj.mj_step(robot.model, robot.data)
        if robot.data.warning.number.any():
            raise FloatingPointError("MuJoCo reported a simulation warning.")
