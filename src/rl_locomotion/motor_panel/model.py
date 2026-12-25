"""MuJoCo transforms for the live mirror and isolated Sim2Motor test bench."""

from math import isfinite
from pathlib import Path

import fast_simplification
import mujoco as mj
import numpy as np
import yaml

from .. import ROBOT_DIR
from ..simulation._sim2motor.layered import ActuatorKernel, ActuatorSpec, Controller, Friction
from ..simulation.scene import D1MaxSimulation
from .joint_drive import jog_delta, jog_field, validate_jog
from .udp_bench import BenchLink
from .udp_jog import axis_profiles, pulse_target


class Model:
    """Keep encoder angles distinct from display coordinates and simulated targets."""

    def __init__(self, mapping: Path | None = None):
        """Load the project model and, optionally, a named offline coordinate fit."""
        self.model = model = mj.MjModel.from_xml_path(str(ROBOT_DIR / "scene.xml"))
        model.opt.disableflags |= int(mj.mjtDisableBit.mjDSBL_CONTACT)
        robot = D1MaxSimulation(model, profile="original")
        robot.reset()
        self.data = robot.data
        self.motors = motors = robot.motors
        self.names = motors.hardware_names
        self.initial = self.data.qpos[motors.qpos_ids].copy()
        self.ids = model.dof_jntid[motors.dof_ids]
        self.hubs = model.jnt_bodyid[self.ids[motors.wheels]]
        self.axes = []
        for i, j in enumerate(self.ids):
            profiles = axis_profiles(motors.groups[i], motors.motion_gains, motors.wheel_modes)
            default = "drive" if i in motors.wheels else "sport"
            self.axes.append(dict(name=self.names[i], joint=model.joint(j).name,
                                  limit=float(motors.limits[i]),
                                  limits=model.jnt_range[j].tolist() if model.jnt_limited[j] else None,
                                  profiles=profiles, defaultProfile=default,
                                  kp=profiles[default]["kp"], kd=profiles[default]["kd"]))
        self.mapping = None
        if mapping:
            rows = yaml.safe_load(mapping.read_text(encoding="utf-8"))["axes"]
            if set(rows) != set(self.names) or any(
                rows[a["name"]]["joint"] != a["joint"] for a in self.axes
            ):
                raise ValueError("Mapping does not match the D1 joint names.")
            self.mapping = np.array([[rows[n]["sign"], rows[n]["offset_rad"]]
                                     for n in self.names], dtype=float).T
            if not np.isfinite(self.mapping).all() or not np.all(abs(self.mapping[0]) == 1):
                raise ValueError("Invalid signs or offsets in the display mapping.")
        self.geoms = np.flatnonzero((model.geom_group == 1) &
                                    (model.geom_type == mj.mjtGeom.mjGEOM_MESH))
        self.parts, self.geometry = self._geometry()

    def _geometry(self):
        """Pack reduced visual meshes in MuJoCo mesh coordinates for the browser."""
        model = self.model
        parts, buffers = [], []
        axes = {model.jnt_bodyid[j]: axis for axis, j in enumerate(self.ids)}
        for geom in self.geoms:
            mesh = model.geom_dataid[geom]
            start = model.mesh_vertadr[mesh]
            vertices = model.mesh_vert[start:start + model.mesh_vertnum[mesh]]
            start = model.mesh_faceadr[mesh]
            faces = model.mesh_face[start:start + model.mesh_facenum[mesh]]
            body = model.geom_bodyid[geom]
            cap = 42000 if model.body(body).name == "BASE_LINK" else 6500 if body in axes else 1500
            if len(faces) > cap:
                vertices, faces = fast_simplification.simplify(
                    vertices.astype(float), faces.copy(), target_count=cap
                )
            parts.append(dict(axis=axes.get(body), vertices=len(vertices), faces=len(faces)))
            buffers.extend((vertices.astype("<f4").tobytes(), faces.astype("<u4").tobytes()))
        return parts, b"".join(buffers)

    def pose(self, q, mapped=False):
        """Apply unmodified measurements by default, including angles outside MJCF limits."""
        model, data = self.model, self.data
        angles = np.asarray(q)
        if mapped:
            if self.mapping is None:
                raise ValueError("No display mapping loaded.")
            sign, offset = self.mapping
            angles = angles * sign + offset
        data.qpos[self.motors.qpos_ids] = angles
        mj.mj_forward(model, data)
        origin = data.body("BASE_LINK").xpos
        transforms = np.column_stack((data.geom_xpos[self.geoms] - origin, data.geom_xmat[self.geoms]))
        # The wheel link's X axis is radial even when its compiled mesh frame differs.
        spokes = data.xmat[self.hubs].reshape(-1, 3, 3)[:, :, 0]
        return {"angles": angles.tolist(), "parts": transforms.round(7).tolist(),
                "spokes": spokes.round(6).tolist(),
                "anchors": (data.xanchor[self.ids] - origin).round(6).tolist()}

    def rig(self, index, q):
        """Weld other hinges at their current local orientations for a one-DOF test."""
        return self.motors.single_axis_model(index, q)


class Bench:
    """Run one bounded command at a time, independently of the physical robot."""

    def __init__(self, model: Model):
        """Start in observation mode with the shared inward-facing stance."""
        self.scene = model
        self.stopped = False
        self.link = None
        self.reset()

    def reset(self):
        """Return to the initial posture, requiring a new simulated control request."""
        if self.link:
            self.release()
        self.q = self.scene.initial.copy()
        self.v, self.effort = np.zeros((2, 16))
        self.active = None
        self.owned = False
        self.stopped = False
        self.remaining = 0
        self.pulse = None

    def halt(self):
        """Latch a simulated stop until an explicit reset."""
        self.release()
        self.stopped = True

    def release(self):
        """Freeze the simulated axis immediately and drop control."""
        if self.link:
            self.link.close()
            self.link = None
        self.active = None
        self.remaining = 0
        self.pulse = None
        self.v.fill(0)
        self.effort.fill(0)
        self.owned = False

    def acquire(self, *, loopback=False):
        """Open the selected simulation transport only from a released bench."""
        if self.stopped or self.owned:
            raise ValueError("Reset or release the simulated bench first.")
        if loopback:
            self.link = BenchLink(self.scene)
        self.owned = True

    def start(self, command):
        """Validate the complete five-field command before changing any simulated state."""
        if not self.owned or self.stopped or self.active is not None:
            raise ValueError("Bench is not ready.")
        fields = ("position", "velocity", "effort", "kp", "kd", "duration")
        if set(command) != {"name", *fields} or command["name"] not in self.scene.names:
            raise ValueError("Invalid axis or command fields.")
        values = [command[key] for key in fields]
        if not all(type(x) in (float, int) and isfinite(x) for x in values):
            raise ValueError("Expected finite numbers.")
        index = self.scene.names.index(command["name"])
        lo, hi = self.scene.axes[index]["limits"] or (-1e5, 1e5)
        effort = self.scene.motors.limits[index]
        bounds = [(lo, hi), (-50, 50), (-effort, effort), (0, 500), (0, 10), (0.1, 3)]
        if not all(a <= x <= b for x, (a, b) in zip(values, bounds)):
            raise ValueError("Outside simulated command bounds.")
        self.model = self.scene.rig(index, self.q)
        self.data = mj.MjData(self.model)
        self.data.qpos[0] = self.q[index]
        if self.link:
            if not np.isclose(self.model.opt.timestep, 0.002):
                raise ValueError("The loopback bench requires a 2 ms simulation step.")
            values[:5] = self.link.begin(index, self.q, values[:5])
        spec = ActuatorSpec(controller=Controller(kp=values[3], kd=values[4], effort_limit=effort),
                            friction=Friction(model="none"))
        self.motor = ActuatorKernel(spec)
        self.target = tuple(values[:3])
        self.remaining = round(values[5] / self.model.opt.timestep)
        self.active = index
        self.pulse = None

    def jog(self, body):
        """Apply the same single-axis pulse in the isolated MuJoCo bench."""
        if set(body) - {"profile"} != {"name", "delta", "duration"}:
            raise ValueError("Unexpected pulse parameters.")
        name, delta, duration = body["name"], body["delta"], body["duration"]
        validate_jog(self.scene.names, name, delta, duration)
        i = self.scene.names.index(name)
        axis = self.scene.axes[i]
        profile = body.get("profile", axis["defaultProfile"])
        if not isinstance(profile, str) or profile not in axis["profiles"]:
            raise ValueError("Unknown simulated pulse profile.")
        gains = axis["profiles"][profile]
        field = jog_field(name)
        if field == "position" and axis["limits"]:
            lo, hi = axis["limits"]
            if not lo <= self.q[i] + delta <= hi:
                raise ValueError("Pulse would exceed the simulated range.")
        wheel = field == "velocity"
        first = pulse_target(float(self.q[i]), wheel, 0.0, gains)
        self.start(dict(name=name, duration=duration, **first._asdict()))
        self.pulse = (wheel, delta, duration, gains)

    def stop_jog(self):
        """Freeze an active pulse without releasing the simulated bench."""
        if self.pulse and self.active is not None:
            self.v[self.active] = self.effort[self.active] = 0.0
            self.pulse = self.active = None
            self.remaining = 0
            if self.link:
                self.link.sample(self.q, self.v, self.effort, stopped=True)

    def advance(self, steps):
        """Integrate only the selected joint and freeze it at the end of the pulse."""
        if self.active is None:
            return
        i, data, dt = self.active, self.data, self.model.opt.timestep
        for _ in range(min(steps, self.remaining)):
            target = self.target
            if self.pulse:
                wheel, delta, duration, gains = self.pulse
                offset = jog_delta(delta, data.time, duration)
                target = pulse_target(self.target[0], wheel, offset, gains)[:3]
            if self.link and data.time > 0:
                # The first target and its PD gains were already decoded in start().
                target = self.link.command(target)[:3]
            self.effort[i] = self.motor.step(target, self.q[i], self.v[i], dt)["effort"]
            data.qfrc_applied[0] = self.effort[i]
            mj.mj_step(self.model, data)
            self.q[i], self.v[i] = data.qpos[0], data.qvel[0]
            self.remaining -= 1
            if np.any(data.warning.number) or not np.isfinite([self.q[i], self.v[i]]).all():
                self.halt()
                return
            if self.link:
                if not self.remaining:
                    self.v[i] = self.effort[i] = 0
                self.link.sample(self.q, self.v, self.effort, finished=not self.remaining)
        if not self.remaining:
            self.active = None
            self.pulse = None
            self.v[i] = self.effort[i] = 0

    def state(self):
        """Return simulated readings with their own ownership and stop indicators."""
        result = dict(q=self.q.tolist(), v=self.v.tolist(), effort=self.effort.tolist(),
                      active=self.active, owned=self.owned, stopped=self.stopped, jogging=bool(self.pulse))
        if self.link:
            result["loopback"] = self.link.stats.copy()
            if self.link.feedback:
                for key, field in (("q", "position"), ("v", "velocity"), ("effort", "effort")):
                    result[key] = [getattr(self.link.feedback[n], field) for n in self.scene.names]
        return result
