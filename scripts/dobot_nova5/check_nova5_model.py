#!/usr/bin/env python3
"""Check Nova 5 inertias, forward kinematics, position control, and contacts."""

import argparse
import hashlib
import json
import xml.etree.ElementTree as ET

import imageio.v3 as iio
import mujoco
import numpy as np
import yaml

if __package__:
    from .build_nova5_model import EE_SITE, JOINT_NAMES, ROBOT_DIR
    from .download_description import REVISION, ROOT, SOURCE_HASHES, URDF_FILE, require_description
else:
    from build_nova5_model import EE_SITE, JOINT_NAMES, ROBOT_DIR
    from download_description import REVISION, ROOT, SOURCE_HASHES, URDF_FILE, require_description


RESULT_DIR = ROOT / "results/dobot_nova5"


def rotation(axis, angle):
    """Return a right-handed 3-by-3 rotation from an axis and an angle in radians."""
    unit = np.asarray(axis, dtype=float)
    unit = unit / np.linalg.norm(unit)
    skew = np.cross(np.eye(3), unit)
    return np.eye(3) + np.sin(angle) * skew + (1 - np.cos(angle)) * (skew @ skew)


def urdf_poses(source, angles):
    """Compute world poses by traversing the pinned URDF from its fixed root.

    Args:
        source: Original URDF with the parent joints listed before the children.
        angles: Joint positions in radians in `JOINT_NAMES` order.

    Returns:
        A mapping from link names to world positions and rotation matrices.
    """
    positions = dict(zip(JOINT_NAMES, angles, strict=True))
    poses = {"dummy_link": (np.zeros(3), np.eye(3))}
    for joint in source.findall("joint"):
        parent = joint.find("parent").attrib["link"]
        child = joint.find("child").attrib["link"]
        xyz, basis = poses[parent]
        origin = joint.find("origin")
        if origin is not None:
            offset = np.fromstring(origin.attrib.get("xyz", "0 0 0"), sep=" ")
            roll, pitch, yaw = np.fromstring(origin.attrib.get("rpy", "0 0 0"), sep=" ")
            xyz = xyz + basis @ offset
            basis = basis @ rotation([0, 0, 1], yaw) @ rotation([0, 1, 0], pitch) @ rotation([1, 0, 0], roll)
        if joint.attrib["type"] == "revolute":
            axis = np.fromstring(joint.find("axis").attrib["xyz"], sep=" ")
            basis = basis @ rotation(axis, positions[joint.attrib["name"]])
        poses[child] = xyz, basis
    return poses


def check_inertias(model, source):
    """Compare compiled body inertia properties against the original URDF."""
    total_mass = 0.0
    for link in source.findall("link[inertial]"):
        body = model.body(link.attrib["name"])
        inertial = link.find("inertial")
        mass = float(inertial.find("mass").attrib["value"])
        total_mass += mass
        np.testing.assert_allclose(body.mass, mass, atol=1e-10, rtol=0)
        origin = np.fromstring(inertial.find("origin").attrib["xyz"], sep=" ")
        np.testing.assert_allclose(body.ipos, origin, atol=1e-10, rtol=0)
        tensor = inertial.find("inertia").attrib
        expected = np.array([
            [float(tensor[f"i{min(row, column)}{max(row, column)}"]) for column in "xyz"] for row in "xyz"
        ])
        basis = np.empty(9)
        mujoco.mju_quat2Mat(basis, body.iquat)
        basis = basis.reshape(3, 3)
        actual = basis @ np.diag(body.inertia) @ basis.T
        np.testing.assert_allclose(actual, expected, atol=1e-8, rtol=0)
    np.testing.assert_allclose(float(model.body_mass.sum()), total_mass, atol=1e-10, rtol=0)
    return total_mass


def contacts(model, data):
    """Summarize active contacts by geom name and signed separation in meters."""
    return [
        {
            "geoms": [model.geom(contact.geom1).name, model.geom(contact.geom2).name],
            "distance_m": float(contact.dist),
        }
        for contact in data.contact
    ]


def check_poses(model, source, config):
    """Verify URDF kinematics, collision-free reference poses, and a folded collision."""
    data = mujoco.MjData(model)
    pose_results = {}
    for name, angles in config["poses"].items():
        mujoco.mj_resetDataKeyframe(model, data, model.key(name).id)
        np.testing.assert_allclose(data.qpos, angles, atol=1e-12, rtol=0)
        mujoco.mj_forward(model, data)
        expected = urdf_poses(source, angles)
        position_errors = []
        rotation_errors = []
        for link, (position, basis) in expected.items():
            body = data.body(link)
            position_errors.append(float(np.linalg.norm(body.xpos - position)))
            rotation_errors.append(float(np.max(np.abs(body.xmat.reshape(3, 3) - basis))))
        site = data.site(EE_SITE)
        np.testing.assert_allclose(site.xpos, expected["Link6"][0], atol=5e-6, rtol=0)
        np.testing.assert_allclose(site.xmat.reshape(3, 3), expected["Link6"][1], atol=5e-6, rtol=0)
        position_error = max(position_errors)
        rotation_error = max(rotation_errors)
        assert position_error < 5e-6, f"Forward kinematics position error at {name} is {position_error} m."
        assert rotation_error < 5e-6, f"Forward kinematics rotation matrix error at {name} is {rotation_error}."
        assert data.ncon == 0, f"Unexpected contacts at {name}: {contacts(model, data)}"
        pose_results[name] = {
            "max_link_position_error_m": position_error,
            "max_link_rotation_matrix_error": rotation_error,
            "contact_count": data.ncon,
        }
    data.qpos[:] = config["collision_probe"]
    mujoco.mj_forward(model, data)
    collision_contacts = [
        contact for contact in contacts(model, data)
        if all(name.endswith("_collision") for name in contact["geoms"]) and contact["distance_m"] < 0
    ]
    assert collision_contacts, "The folded pose did not produce the expected arm self-contact."
    return {"poses": pose_results, "collision_probe_contacts": collision_contacts}


def check_joint_limits(model, source, config):
    """Check source position ranges and compiled limit activation on both sides."""
    data = mujoco.MjData(model)
    key_id = model.key("inspection").id
    active_limit = mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT
    for index, name in enumerate(JOINT_NAMES):
        joint = model.joint(name)
        actuator = model.actuator(f"{name}_position")
        limit = source.find(f"joint[@name='{name}']/limit").attrib
        bounds = [float(limit[side]) for side in ("lower", "upper")]
        torque = config["position_control"]["torque_limit_nm"][index]
        assert joint.type[0] == mujoco.mjtJoint.mjJNT_HINGE and joint.limited[0], name
        assert actuator.ctrllimited[0] and actuator.forcelimited[0], name
        assert joint.id == actuator.trnid[0] and actuator.id == index, name
        np.testing.assert_allclose(joint.range, bounds, atol=1e-10, rtol=0)
        np.testing.assert_allclose(actuator.ctrlrange, bounds, atol=1e-10, rtol=0)
        np.testing.assert_allclose(actuator.forcerange, [-torque, torque], atol=1e-10, rtol=0)
        for outside_position in (bounds[0] - 0.02, bounds[1] + 0.02):
            mujoco.mj_resetDataKeyframe(model, data, key_id)
            data.qpos[joint.qposadr[0]] = outside_position
            mujoco.mj_forward(model, data)
            assert np.any((data.efc_type == active_limit) & (data.efc_id == joint.id)), name


def check_position_control(model, config):
    """Track positive and negative commands on each axis under gravity."""
    data = mujoco.MjData(model)
    key_id = model.key("inspection").id
    increment = min(0.35, config["max_target_speed_rad_s"]) * model.opt.timestep
    torque_limits = np.asarray(config["position_control"]["torque_limit_nm"])
    results = {}
    for index, name in enumerate(JOINT_NAMES):
        directions = {}
        for sign, direction in ((-1, "negative"), (1, "positive")):
            mujoco.mj_resetDataKeyframe(model, data, key_id)
            home = data.qpos.copy()
            time_steps = round(1.8 / model.opt.timestep)
            peak_force = 0.0
            for step in range(time_steps):
                data.ctrl[index] = home[index] + sign * min(0.25, increment * (step + 1))
                mujoco.mj_step(model, data)
                peak_force = max(peak_force, abs(float(data.actuator_force[index])))
                assert np.all(np.abs(data.actuator_force) <= torque_limits + 1e-9), name
                assert data.ncon == 0, f"Unexpected contacts while tracking {name}: {contacts(model, data)}"
            error = float(np.max(np.abs(data.qpos - data.ctrl)))
            assert np.isfinite(data.qpos).all() and not any(warning.number for warning in data.warning), name
            assert sign * (data.qpos[index] - home[index]) > 0.20 and error < 0.015, (name, direction, error)
            directions[direction] = {"max_final_joint_error_rad": error, "peak_actuator_force_nm": peak_force}
        results[name] = directions
    return results


def verify_build():
    """Return the build manifest after checking the pinned source and generated XML hashes."""
    manifest_path = ROBOT_DIR / "manifest.json"
    if not manifest_path.is_file():
        raise FileNotFoundError("Run python scripts/dobot_nova5/build_nova5_model.py to generate the scene.")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    if manifest["source_revision"] != REVISION or manifest["source_file_sha256"] != SOURCE_HASHES:
        raise ValueError("The generated Nova 5 model uses a different source revision. Rebuild the scene.")
    expected_hashes = {
        **manifest["generated_sha256"],
        "config.yaml": manifest["config_sha256"],
        **{f"meshes/{name.rsplit('/', 1)[-1]}": digest for name, digest in SOURCE_HASHES.items() if name.endswith(".STL")},
    }
    for name, expected in expected_hashes.items():
        if hashlib.sha256((ROBOT_DIR / name).read_bytes()).hexdigest() != expected:
            raise ValueError(f"The Nova 5 build is out of date or incomplete at {name}. Rebuild the scene.")
    return manifest


def save_home_image(model):
    """Render the fixed-base arm in its home pose to the results directory."""
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultFreeCamera(model, camera)
    camera.azimuth = 135
    camera.elevation = -18
    camera.distance = 1.8
    with mujoco.Renderer(model, height=600, width=800) as renderer:
        renderer.update_scene(data, camera=camera)
        iio.imwrite(RESULT_DIR / "home.png", renderer.render())


def main():
    """Validate the fixed-base scene and write its report and home image."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    try:
        cache = require_description()
        manifest = verify_build()
        source = ET.parse(cache / URDF_FILE).getroot()
        config = yaml.safe_load((ROBOT_DIR / "config.yaml").read_bytes())
        model = mujoco.MjModel.from_xml_path(str(ROBOT_DIR / "scene.xml"))
        assert (model.nq, model.nv, model.nu) == (6, 6, 6), "Expected six fixed-base arm joints and actuators."
        mass = check_inertias(model, source)
        poses = check_poses(model, source, config)
        check_joint_limits(model, source, config)
        responses = check_position_control(model, config)
        RESULT_DIR.mkdir(parents=True, exist_ok=True)
        save_home_image(model)
        report = {
            "status": "passed",
            "source_revision": manifest["source_revision"],
            "mujoco_version": mujoco.__version__,
            "mass_kg": mass,
            "joint_limits_checked": list(JOINT_NAMES),
            **poses,
            "position_control": responses,
        }
        (RESULT_DIR / "validation.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    except (OSError, ValueError, AssertionError) as error:
        parser.exit(1, f"Nova 5 validation failed. {error}\n")
    print(f"Nova 5 validation passed. Report and home image are at {RESULT_DIR}.")


if __name__ == "__main__":
    main()
