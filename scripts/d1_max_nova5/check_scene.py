#!/usr/bin/env python3
"""Validate rigid mounting and gravity in the combined D1 Max and Nova 5 scene."""

import argparse
import hashlib
import json
import math

import imageio.v3 as iio
import mujoco
import numpy as np

if __package__:
    from .build_scene import ROOT, SCENE_DIR, model_inputs, mount_surfaces
else:
    from build_scene import ROOT, SCENE_DIR, model_inputs, mount_surfaces


RESULT_DIR = ROOT / "results/d1_max_nova5"


def load_manifest():
    """Verify that the compiled scene still matches its configuration and components."""
    manifest_path = SCENE_DIR / "manifest.json"
    if not manifest_path.is_file():
        raise FileNotFoundError("Run python scripts/d1_max_nova5/build_scene.py first.")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    files = {"config.yaml": manifest["config_sha256"], "scene.xml": manifest["scene_sha256"]}
    if manifest["component_sha256"] != model_inputs() or any(
        expected != hashlib.sha256((SCENE_DIR / name).read_bytes()).hexdigest()
        for name, expected in files.items()
    ):
        raise ValueError("The combined scene is out of date. Run python scripts/d1_max_nova5/build_scene.py again.")
    return manifest


def mount_error(data, dog_id, arm_id, position, rotation):
    """Return position and rotation errors for the arm pose relative to the dog."""
    dog_rotation = data.xmat[dog_id].reshape(3, 3)
    actual_position = dog_rotation.T @ (data.xpos[arm_id] - data.xpos[dog_id])
    actual_rotation = dog_rotation.T @ data.xmat[arm_id].reshape(3, 3)
    return float(np.linalg.norm(actual_position - position)), float(np.max(np.abs(actual_rotation - rotation)))


def check_mount_and_load(model, manifest):
    """Check that the base supports the arm mass and that the mount stays rigid."""
    assert (model.nq, model.nv, model.nu) == (29, 28, 22), "Unexpected joint or actuator dimensions."
    dog_id, arm_id = model.body("BASE_LINK").id, model.body("nova5_base_link").id
    assert np.count_nonzero(model.jnt_type == mujoco.mjtJoint.mjJNT_FREE) == 1
    assert model.body_jntnum[arm_id] == 0 and model.body_weldid[arm_id] == dog_id, "The arm base is not rigidly mounted."
    assert model.neq == 0, "The mount should be rigid through the body hierarchy."

    position = np.asarray(manifest["mount_position_base_m"])
    rotation = np.empty(9)
    mujoco.mju_quat2Mat(rotation, np.asarray(manifest["mount_quaternion_wxyz"]))
    rotation = rotation.reshape(3, 3)
    data = mujoco.MjData(model)
    base = model.joint("floating_base")
    base_qpos = base.qposadr[0]
    base_z_dof = base.dofadr[0] + 2
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    assert data.ncon == 0, "The combined home pose starts in collision."
    roof_height, arm_bottom = mount_surfaces(model, data)
    clearance = arm_bottom - roof_height
    np.testing.assert_allclose(clearance, manifest["mount_clearance_m"], atol=2e-6, rtol=0)
    mass = float(model.body_mass.sum())
    np.testing.assert_allclose(mass, manifest["masses_kg"]["combined"], atol=5e-5, rtol=0)
    net_weight = float(data.qfrc_bias[base_z_dof] - data.qfrc_gravcomp[base_z_dof])
    np.testing.assert_allclose(net_weight, mass * abs(model.opt.gravity[2]), atol=1e-6, rtol=0)

    home_error = mount_error(data, dog_id, arm_id, position, rotation)
    data.qpos[base_qpos:base_qpos + 3] += [0.2, -0.1, 0.15]
    data.qpos[base_qpos + 3:base_qpos + 7] = [math.cos(0.15), 0, math.sin(0.15), 0]
    mujoco.mj_forward(model, data)
    tilted_error = mount_error(data, dog_id, arm_id, position, rotation)

    mujoco.mj_resetDataKeyframe(model, data, model.key("drop").id)
    ground_id = model.geom("ground").id
    ground_contact_steps = 0
    for _ in range(round(0.55 / model.opt.timestep)):
        mujoco.mj_step(model, data)
        if any(ground_id in (contact.geom1, contact.geom2) for contact in data.contact):
            ground_contact_steps += 1
    mujoco.mj_forward(model, data)
    drop_error = mount_error(data, dog_id, arm_id, position, rotation)
    assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all(), "The passive drop produced invalid state values."
    assert not any(warning.number for warning in data.warning), "The passive drop produced numerical warnings."
    assert ground_contact_steps > 0, "The passive drop did not reach the ground."

    max_position_error = max(error[0] for error in (home_error, tilted_error, drop_error))
    max_rotation_error = max(error[1] for error in (home_error, tilted_error, drop_error))
    assert max_position_error < 2e-6 and max_rotation_error < 2e-6, (max_position_error, max_rotation_error)
    return {
        "status": "passed",
        "mujoco_version": mujoco.__version__,
        "source_masses_kg": manifest["masses_kg"],
        "compiled_mass_kg": mass,
        "net_base_weight_n": net_weight,
        "mount_position_base_m": manifest["mount_position_base_m"],
        "mount_roof_surface_base_m": roof_height,
        "arm_base_clearance_m": clearance,
        "max_mount_position_error_m": max_position_error,
        "max_mount_rotation_matrix_error": max_rotation_error,
        "passive_drop_ground_contact_steps": ground_contact_steps,
        "scene_sha256": manifest["scene_sha256"],
    }


def render_home(model):
    """Save the combined reference pose as an offscreen image."""
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultFreeCamera(model, camera)
    camera.azimuth = 135
    camera.elevation = -19
    camera.distance = 2.9
    with mujoco.Renderer(model, height=720, width=960) as renderer:
        renderer.update_scene(data, camera=camera)
        iio.imwrite(RESULT_DIR / "home.png", renderer.render())


def main():
    """Run the combined-scene checks and write a report and home render."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    try:
        manifest = load_manifest()
        model = mujoco.MjModel.from_xml_path(str(SCENE_DIR / "scene.xml"))
        report = check_mount_and_load(model, manifest)
        RESULT_DIR.mkdir(parents=True, exist_ok=True)
        render_home(model)
        (RESULT_DIR / "validation.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    except (OSError, ValueError, AssertionError) as error:
        parser.exit(1, f"Combined scene validation failed. {error}\n")
    print(f"Rigid mount and gravity checks passed. Report and home image are at {RESULT_DIR}.")


if __name__ == "__main__":
    main()
