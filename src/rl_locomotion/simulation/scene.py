"""Shared physical scene and reset for D1 Max manual and policy control."""

from pathlib import Path

import mujoco as mj
import numpy as np

from .. import ROBOT_DIR
from .actuators import LEGS, D1MaxActuators


def _physics_spec(filename: str) -> mj.MjSpec:
    """Preserve collision meshes and explicit inertias for headless rollouts."""
    spec = mj.MjSpec.from_file(str(ROBOT_DIR / filename))
    for geom in list(spec.geoms):
        if geom.meshname and not (geom.conaffinity or geom.contype):
            spec.delete(geom)
    used = {geom.meshname for geom in spec.geoms}
    for mesh in list(spec.meshes):
        if mesh.name not in used:
            spec.delete(mesh)
    return spec


def flat_scene() -> mj.MjSpec:
    """Load the floating-base robot and floor with contacts enabled."""
    return _physics_spec("scene.xml")


def bench_spec(*, ground: bool = False) -> mj.MjSpec:
    """Load the robot without gravity or contacts, optionally retaining the floor."""
    spec = flat_scene() if ground else _physics_spec("robot.xml")
    spec.option.gravity[:] = 0
    spec.option.disableflags |= int(mj.mjtDisableBit.mjDSBL_CONTACT)
    return spec


def place_on_ground(model: mj.MjModel, data: mj.MjData, tires: list[int]) -> None:
    """Shift the base to rest the lowest rim on z=0.

    The change updates qpos only. Call mj_forward before reading the new pose.
    """
    mj.mj_forward(model, data)
    # Include the lower rim because hip abduction tilts the wheel cylinders.
    tilt = np.abs(data.geom_xmat[tires, 8])
    radius, half_width = model.geom_size[tires, :2].T
    bottom = data.geom_xpos[tires, 2] - half_width * tilt - radius * np.sqrt(1 - tilt**2)
    data.qpos[2] -= bottom.min()


def visual_model() -> mj.MjModel:
    """Simplify only visual triangles in memory, preserving joints and collisions."""
    import trimesh

    spec = mj.MjSpec.from_file(str(ROBOT_DIR / "scene.xml"))
    for mesh in spec.meshes:
        shape = trimesh.load_mesh(ROBOT_DIR / "meshes" / mesh.file)
        count = 36000 if mesh.name == "BASE_LINK" else 4500
        if mesh.name.endswith("_FOOT_LINK"):
            count = 8500
        if len(shape.faces) > count:
            # Merge duplicated STL vertices first to preserve connected surfaces.
            shape.merge_vertices(merge_norm=True, merge_tex=True)
            shape = shape.simplify_quadric_decimation(face_count=count, aggression=4)
            mesh.file = mesh.content_type = ""
            mesh.uservert = shape.vertices.ravel().tolist()
            mesh.userface = shape.faces.ravel().tolist()
    spec.visual.quality.offsamples = 2
    spec.visual.quality.shadowsize = 1024
    spec.visual.global_.fovy = 38
    # A spoke on the outer face makes rotation visible on uniform tire meshes.
    for leg, side in zip(LEGS, (-1, 1, -1, 1), strict=True):
        spec.body(leg + "_FOOT_LINK").add_geom(
            type=mj.mjtGeom.mjGEOM_CAPSULE,
            fromto=[0.012, side * 0.034, 0, 0.076, side * 0.034, 0],
            size=[0.005, 0, 0],
            contype=0,
            conaffinity=0,
            density=0,
            group=1,
            rgba=[0.13, 0.87, 0.73, 1],
        )
    model = spec.compile()
    model.vis.headlight.diffuse[:] = 0.32
    model.vis.headlight.ambient[:] = 0.43
    model.light_diffuse[:] = 0.44
    model.mat_reflectance[:] = 0
    model.light_dir[0] = [-0.18, 0.13, -1]
    model.vis.map.shadowscale = 1.6
    model.vis.map.shadowclip = 2.5
    model.vis.map.znear = 0.02
    model.vis.map.zfar = 18
    return model


class D1MaxSimulation:
    """Bind one floating-base robot, its joint layout and its own motor state."""

    def __init__(self, model: mj.MjModel, *, profile: str,
                 calibration: Path = ROBOT_DIR / "d1_max_actuators.yaml"):
        """Bind a fresh model. Call reset before the first control step."""
        self.model = model
        self.motors = motors = D1MaxActuators(model, calibration, profile=profile)
        self.data = mj.MjData(model)
        self.base = self.data.body("BASE_LINK")
        self.leg_q = motors.qpos_ids[motors.legs]
        self.leg_v = motors.dof_ids[motors.legs]
        self.wheel_v = motors.dof_ids[motors.wheels]
        self.leg_limits = model.jnt_range[model.dof_jntid[self.leg_v]].T
        self.stems = motors.wheel_stems
        self.side = np.array([1 if name.endswith("R") else -1 for name in self.stems])
        self.standing = mj.mj_name2id(model, mj.mjtObj.mjOBJ_KEY, "standing")
        if self.standing < 0:
            raise ValueError("Missing standing keyframe. Run python scripts/d1_max/build_d1_model.py.")
        self.stance = model.key_qpos[self.standing, self.leg_q]

    def reset(self) -> None:
        """Restore the inward-facing stance at ground level and clear motor histories."""
        model, data = self.model, self.data
        mj.mj_resetDataKeyframe(model, data, self.standing)
        mj.mj_forward(model, data)
        self.motors.reset()
