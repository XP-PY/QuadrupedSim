"""Sim2Motor output-side actuators for the D1 Max MuJoCo model."""

from collections import deque
from pathlib import Path

import mujoco
import numpy as np
import yaml
from numpy.typing import ArrayLike

from .. import ROBOT_DIR
from ._sim2motor.layered import ActuatorKernel, ActuatorSpec, Controller, Friction

BODY_PROFILES = ("original", "flat_ground", "legs", "wheels", "hybrid", "full")

# Canonical MJCF order for display and kinematic fitting. A motor bank
# uses the wheel order of its own YAML instead of assuming this order.
LEGS = ("FAR", "FBL", "RAR", "RBL")


def tire_ids(model: mujoco.MjModel, stems: tuple[str, ...] = LEGS) -> list[int]:
    """Resolve tire collision geometries in the requested leg order."""
    return [model.geom(f"{stem}_FOOT_LINK_collision").id for stem in stems]


def _vector(values: ArrayLike, size: int, name: str) -> np.ndarray:
    """Validate an entire vector before advancing any motor history."""
    result = np.asarray(values, dtype=float)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f"{name} must contain {size} finite values in a flat vector.")
    return result


class D1MaxActuators:
    """Bind 16 independent Sim2Motor kernels to one D1 Max simulation.

    Full vectors follow the YAML axis order given by hardware_names. The
    legs and wheels arrays select the two action groups in that order.
    Use one instance per simulation state and reset it with the MuJoCo data.
    """

    def __init__(
        self,
        model: mujoco.MjModel,
        config_path: Path = ROBOT_DIR / "d1_max_actuators.yaml",
        *,
        profile: str = "original",
    ) -> None:
        """Bind the drives to a fresh model and optionally apply a ground profile.

        Args:
            model: Independent MJCF model. Non-original profiles modify it in place.
            config_path: Actuator calibration YAML.
            profile: Original, flat_ground, or a transfer experiment. Legs and
                wheels select only that group. Full transfers all axes. Hybrid
                retains ground wheel losses but transfers inertia and timing.
        """
        if profile not in BODY_PROFILES:
            raise ValueError(f"Unknown whole-body profile: {profile!r}.")
        self.profile = profile
        self.model = model
        config = yaml.safe_load(Path(config_path).read_text(encoding="utf-8"))
        self._flat_ground = config.get("flat_ground")
        self.udp_position_limits = config.get("udp_position_limits_rad", {})
        self.suspended = config.get("suspended", {})
        stems, self.hardware_names, groups = zip(*config["axes"], strict=True)
        self.groups = np.asarray(groups)
        self.wheels = np.flatnonzero(np.equal(groups, "wheel"))
        self.legs = np.flatnonzero(np.not_equal(groups, "wheel"))
        if (
            len(stems) != 16
            or len(set(stems)) != 16
            or len(set(self.hardware_names)) != 16
            or self.wheels.size != 4
        ):
            raise ValueError("Expected 12 leg axes and 4 wheels with unique names.")

        self.wheel_stems = tuple(stems[i].removesuffix("_FOOT") for i in self.wheels)
        joints = [model.joint(f"{stem}_JOINT") for stem in stems]
        motors = [model.actuator(f"{stem}_MOTOR") for stem in stems]
        for joint, motor in zip(joints, motors, strict=True):
            if (
                joint.type[0] != mujoco.mjtJoint.mjJNT_HINGE
                or motor.trntype[0] != mujoco.mjtTrn.mjTRN_JOINT
                or motor.trnid[0] != joint.id
                or motor.gear[0] != 1
                or motor.dyntype[0] != mujoco.mjtDyn.mjDYN_NONE
                or motor.gaintype[0] != mujoco.mjtGain.mjGAIN_FIXED
                or motor.gainprm[0] != 1
                or motor.biastype[0] != mujoco.mjtBias.mjBIAS_NONE
            ):
                raise ValueError(f"Expected a unit torque motor for {joint.name}.")
        self.qpos_ids = np.array([j.qposadr[0] for j in joints])
        self.dof_ids = np.array([j.dofadr[0] for j in joints])
        self.ctrl_ids = np.array([a.id for a in motors])

        self.leg_gains = config["leg_gains"]
        self.motion_gains = {}
        for motion, changes in config.get("motion_overrides", {"sport": {}}).items():
            if changes.keys() - self.leg_gains.keys():
                raise ValueError(f"Unknown leg group in {motion!r}.")
            gains = {}
            for name, base in self.leg_gains.items():
                pair = {**base, **changes.get(name, {})}
                if set(pair) != {"kp", "kd"} or not all(
                    np.isfinite(value) and value >= 0 for value in pair.values()
                ):
                    raise ValueError(f"Invalid {name} gains for {motion!r}.")
                gains[name] = pair
            self.motion_gains[motion] = gains
        if "sport" not in self.motion_gains:
            raise ValueError("The default sport gains are required.")
        self.wheel_modes = config["wheel_modes"]
        for mode in self.wheel_modes.values():
            if not np.isfinite([mode["kd"], mode["ff_per_rad_s"]]).all() or mode["kd"] < 0:
                raise ValueError("Invalid wheel gains.")
        transferred = self._transfer_parameters(profile)
        self._kernels: list[ActuatorKernel] = []
        for group in groups:
            if group == "wheel":
                drive = config["wheel"]
                gains = {"kp": 0.0, "kd": self.wheel_modes["drive"]["kd"]}
            else:
                drive = config["leg"]
                gains = self.leg_gains[group]
            if group in transferred:
                p = transferred[group]
                drive = dict(drive, delay_steps=p["delay_steps"], response_time=p["response_time"])
            controller = Controller(
                domain="torque",
                mode="position",
                max_delay_steps=drive["delay_steps"],
                **drive,
                **gains,
            )
            # MuJoCo already integrates the joint damping and reflected inertia.
            spec = ActuatorSpec(controller=controller, friction=Friction(model="none"))
            self._kernels.append(ActuatorKernel(spec))
        self.limits = np.array([k.spec.controller.effort_limit for k in self._kernels])
        if profile != "original":
            self.apply_flat_ground()
        if transferred:
            for i, group in enumerate(groups):
                if group not in transferred:
                    continue
                p = transferred[group]
                dof = self.dof_ids[i]
                model.dof_armature[dof] = p["armature"]
                if group != "wheel" or profile != "hybrid":
                    model.dof_damping[dof] = p["damping"]
                    model.dof_frictionloss[dof] = p["frictionloss"]
            mujoco.mj_setConst(model, mujoco.MjData(model))
        # Sim2Motor delays targets and feedforward. Keep the selected gain in sync.
        delays = [kernel.spec.controller.delay_steps for kernel in self._kernels]
        self._mode_history = deque(maxlen=delays[self.wheels[0]] + 1)
        self._legs_by_delay = {}
        for i in self.legs:
            self._legs_by_delay.setdefault(delays[i], []).append(i)
        self._motion_history = deque(maxlen=max(self._legs_by_delay) + 1)
        self._active_motion = {}

    def _transfer_parameters(self, profile: str) -> dict:
        """Resolve the left-front measurement for each requested motor group."""
        if profile in ("original", "flat_ground"):
            return {}
        if not np.isclose(self.model.opt.timestep, 0.002):
            raise ValueError("Whole-body transfer requires a 2 ms physics step.")
        source = {group: name for group, name in zip(self.groups, self.hardware_names, strict=True)
                  if name.startswith("fl")}
        result = {}
        for group in set(self.groups):
            if (profile == "legs" and group == "wheel") or (profile == "wheels" and group != "wheel"):
                continue
            if source.get(group) not in self.suspended:
                raise ValueError(f"Missing left-front calibration for {group}.")
            p = self.suspended[source[group]]
            values = np.array([p[k] for k in ("damping", "frictionloss", "armature", "response_time")])
            if not np.isfinite(values).all() or np.any(values < 0):
                raise ValueError(f"Invalid transfer parameters for {group}.")
            result[group] = p
        return result

    def single_axis_model(self, index, angles, *, gravity=(0.0, 0.0, 0.0)):
        """Build a contact-free rig with the base and other hinges fixed.

        Args:
            index: Selected motor in hardware order.
            angles: All 16 initial MJCF hinge angles in radians.
            gravity: Gravity in base coordinates, in m/s².

        Returns:
            An independent one-DOF model driven through qfrc_applied.
        """
        q = _vector(angles, 16, "angles")
        spec = mujoco.MjSpec.from_file(str(ROBOT_DIR / "robot.xml"))
        spec.option.gravity[:] = gravity
        for collection in (spec.keys, spec.actuators, spec.geoms, spec.meshes):
            for item in list(collection):
                spec.delete(item)
        ids = self.model.dof_jntid[self.dof_ids]
        joints = {self.model.joint(j).name: i for i, j in enumerate(ids)}
        for joint in list(spec.joints):
            axis = joints.get(joint.name)
            if axis == index:
                continue
            if axis is not None:
                body = spec.body(self.model.body(self.model.jnt_bodyid[ids[axis]]).name)
                rotation = np.empty(4)
                mujoco.mju_axisAngle2Quat(rotation, joint.axis, q[axis])
                mujoco.mju_mulQuat(rotation, body.quat.copy(), rotation.copy())
                body.quat[:] = rotation
            spec.delete(joint)
        return spec.compile()

    def suspended_motor(self, rig, index, kp, kd, *, parameters=None):
        """Configure one isolated rig and return a fresh Sim2Motor kernel.

        Args:
            rig: Model returned by single_axis_model. Only its losses and
                reflected inertia are modified. Create fresh data afterwards.
            index: Hardware index of the selected joint.
            kp: Position gain from the command, in N m/rad.
            kd: Velocity gain from the command, in N m s/rad.
            parameters: Optional fit candidate in place of the saved axis profile.

        Returns:
            A torque controller with the delay identified at a 2 ms timestep.
        """
        name = self.hardware_names[index]
        expected = self.model.joint(self.model.dof_jntid[self.dof_ids[index]]).name
        if rig.nv != 1 or rig.joint(0).name != expected or not np.isclose(rig.opt.timestep, 0.002):
            raise ValueError(f"Expected a 2 ms single-axis rig for {name}.")
        p = self.suspended[name] if parameters is None else parameters
        losses = [p["damping"], p["frictionloss"], p["armature"]]
        if not np.isfinite(losses).all() or min(losses) < 0:
            raise ValueError("Invalid suspended joint parameters.")
        delay = p["delay_steps"]
        controller = Controller(kp=kp, kd=kd, effort_limit=float(self.limits[index]),
                                delay_steps=delay, max_delay_steps=delay,
                                response_time=p["response_time"])
        kernel = ActuatorKernel(ActuatorSpec(controller=controller, friction=Friction(model="none")))
        rig.dof_damping[0], rig.dof_frictionloss[0], rig.dof_armature[0] = losses
        mujoco.mj_setConst(rig, mujoco.MjData(rig))
        return kernel

    def wheel_contact_ids(self) -> list[int]:
        """Resolve the four tire geoms and floor of the D1 Max flat scene."""
        return tire_ids(self.model, self.wheel_stems) + [self.model.geom("ground").id]

    def apply_flat_ground(self) -> None:
        """Replace wheel losses and tire/floor friction on the bound flat model.

        This changes every simulation using the same model, including after
        reset. Use an independent scene model for each comparison.
        """
        cfg = self._flat_ground
        if not cfg:
            raise ValueError("Missing flat_ground wheel calibration.")
        friction = np.asarray(cfg["friction"], dtype=float)
        loss = np.array([cfg["damping"], cfg["frictionloss"]], dtype=float)
        if friction.shape != (3,) or loss.shape != (2,):
            raise ValueError("Expected three contact coefficients and two wheel losses.")
        values = np.concatenate((friction, loss))
        if not np.isfinite(values).all() or np.any(values < 0):
            raise ValueError("Wheel calibration must be finite and nonnegative.")
        geoms = self.wheel_contact_ids()
        dofs = self.dof_ids[self.wheels]
        self.model.dof_damping[dofs] = loss[0]
        self.model.dof_frictionloss[dofs] = loss[1]
        self.model.geom_friction[geoms] = friction

    def reset(self) -> None:
        """Clear all drive states so the next command primes the delay history."""
        self._mode_history.clear()
        self._motion_history.clear()
        self._active_motion.clear()
        for kernel in self._kernels:
            kernel.reset()

    def step(
        self,
        position: ArrayLike,
        velocity: ArrayLike,
        target_position: ArrayLike,
        target_velocity: ArrayLike,
        dt: float,
        *,
        wheel_mode: str,
        motion: str = "sport",
        feedforward: ArrayLike | None = None,
    ) -> np.ndarray:
        """Advance the drives once without advancing MuJoCo.

        Args:
            position: Current angles in rad, shape (16,).
            velocity: Current angular velocities in rad/s, shape (16,).
            target_position: Target angles in rad, shape (16,). Wheel kp is zero.
            target_velocity: Target angular velocities in rad/s, shape (16,).
            dt: Step duration in seconds.
            wheel_mode: Shared wheel gain set, either "hold" or "drive".
            motion: Leg gain profile for the incoming targets, independent of wheel_mode.
                It follows the configured leg delay and does not select a posture.
            feedforward: Complete feedforward torque in N m, shape (16,).
                If omitted, use zero on legs and the configured wheel speed term.

        Returns:
            Joint torques in N m before MuJoCo passive forces, shape (16,).
        """
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError("Step duration must be finite and positive.")
        if wheel_mode not in self.wheel_modes:
            raise ValueError(f"Unknown wheel mode {wheel_mode!r}.")
        if motion not in self.motion_gains:
            raise ValueError(f"Unknown leg motion {motion!r}.")
        q = _vector(position, 16, "position")
        dq = _vector(velocity, 16, "velocity")
        q_ref = _vector(target_position, 16, "target_position")
        dq_ref = _vector(target_velocity, 16, "target_velocity")
        if feedforward is None:
            feedforward = np.zeros(16)
            feedforward[self.wheels] = (
                dq_ref[self.wheels] * self.wheel_modes[wheel_mode]["ff_per_rad_s"]
            )
        ff = _vector(feedforward, 16, "feedforward")

        self._motion_history.append(motion)
        for lag, indices in self._legs_by_delay.items():
            delayed = self._motion_history[-min(lag + 1, len(self._motion_history))]
            if delayed == self._active_motion.get(lag):
                continue
            for index in indices:
                pair = self.motion_gains[delayed][self.groups[index]]
                params = self._kernels[index].parameters
                params["controller.kp"] = pair["kp"]
                params["controller.kd"] = pair["kd"]
            self._active_motion[lag] = delayed
        self._mode_history.append(wheel_mode)
        kd = self.wheel_modes[self._mode_history[0]]["kd"]
        for index in self.wheels:
            self._kernels[index].parameters["controller.kd"] = kd
        effort = np.empty(16)
        for i, kernel in enumerate(self._kernels):
            command = (q_ref[i], dq_ref[i], ff[i])
            effort[i] = kernel.step(command, q[i], dq[i], dt)["effort"]
        return effort

    def apply(
        self,
        data: mujoco.MjData,
        leg_positions: ArrayLike,
        wheel_velocities: ArrayLike,
        *,
        wheel_mode: str = "drive",
        motion: str = "sport",
    ) -> np.ndarray:
        """Write 16 torques to data.ctrl immediately before one mj_step.

        Args:
            data: Current state of the bound MuJoCo model.
            leg_positions: Twelve absolute MJCF angles in rad in leg axis order.
            wheel_velocities: Four MJCF speeds in rad/s in wheel axis order.
            wheel_mode: Shared wheel gain set for this command.
            motion: Leg gain profile for the commanded positions.

        Returns:
            Applied torque commands in YAML axis order, in N m.
        """
        if data.model is not self.model:
            raise ValueError("MuJoCo data belongs to a different model.")
        q_ref, dq_ref = np.zeros((2, 16))
        q_ref[self.legs] = _vector(leg_positions, 12, "leg_positions")
        dq_ref[self.wheels] = _vector(wheel_velocities, 4, "wheel_velocities")
        effort = self.step(
            data.qpos[self.qpos_ids],
            data.qvel[self.dof_ids],
            q_ref,
            dq_ref,
            self.model.opt.timestep,
            wheel_mode=wheel_mode,
            motion=motion,
        )
        data.ctrl[self.ctrl_ids] = effort
        return effort
