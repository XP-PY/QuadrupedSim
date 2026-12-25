#!/usr/bin/env python3
"""Validate D1 Max dynamics and kinematics and render verification artifacts."""

import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import time
from zipfile import ZipFile
import xml.etree.ElementTree as ET

import imageio.v3 as iio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

if __package__:
    from .download_urdf import resolve_archive, source_urdf_member
else:
    from download_urdf import resolve_archive, source_urdf_member


ROOT = Path(__file__).resolve().parents[2]


def rotation(axis, angle):
    """Compute a right-handed rotation from an axis and angle.

    A floating-point NumPy array may be normalized in place.

    Args:
        axis: Nonzero three-component rotation axis.
        angle: Rotation angle in radians.

    Returns:
        A 3-by-3 rotation matrix.
    """
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * skew + (1 - np.cos(angle)) * (skew @ skew)


def quaternion_matrix(quaternion):
    """Return a 3-by-3 rotation matrix from a MuJoCo quaternion in wxyz order."""
    matrix = np.empty(9)
    mujoco.mju_quat2Mat(matrix, quaternion)
    return matrix.reshape(3, 3)


def check_source_parameters(model, source):
    """Check the compiled model against the original URDF inertial properties.

    Also check the model dimensions and confirm that visual geoms do not
    participate in contacts.

    Args:
        model: Compiled D1 Max scene.
        source: Original D1 Max URDF root.

    Returns:
        Model dimensions, total mass, and maximum inertial property errors.

    Raises:
        AssertionError: If a property is outside its expected value or tolerance.
    """
    mass_error = inertia_error = com_error = 0.0
    for link in source.findall("link"):
        body = model.body(link.attrib["name"])
        inertial = link.find("inertial")
        mass = float(inertial.find("mass").attrib["value"])
        mass_error = max(mass_error, abs(float(body.mass[0]) - mass))
        if mass > 0:
            expected_com = np.fromstring(inertial.find("origin").attrib["xyz"], sep=" ")
            com_error = max(com_error, float(np.max(np.abs(body.ipos - expected_com))))
        tensor = inertial.find("inertia").attrib
        expected = np.array([[float(tensor[f"i{a}{b}" if a <= b else f"i{b}{a}"]) for b in "xyz"] for a in "xyz"])
        orientation = quaternion_matrix(body.iquat)
        actual = orientation @ np.diag(body.inertia) @ orientation.T
        inertia_error = max(inertia_error, float(np.max(np.abs(actual - expected))))
    # Allow for floating-point error from diagonalizing the full inertia tensor.
    assert mass_error < 1e-9 and inertia_error < 1e-8 and com_error < 1e-10, (mass_error, inertia_error, com_error)
    assert (model.nq, model.nv, model.nu) == (23, 22, 16)
    visual_geoms = [model.geom(link.attrib["name"] + "_visual") for link in source.findall("link")]
    assert all(geom.contype[0] == 0 and geom.conaffinity[0] == 0 for geom in visual_geoms)
    return {"mass_kg": float(model.body_mass.sum()), "link_count": len(source.findall("link")),
            "fixed_joint_count": len(source.findall("joint[@type='fixed']")),
            "actuated_joints": model.nu, "nq": model.nq, "nv": model.nv,
            "max_mass_error_kg": mass_error, "max_com_error_m": com_error, "max_inertia_error_kg_m2": inertia_error}


def check_kinematics(model, source):
    """Compare MuJoCo world-frame poses and axes with URDF forward kinematics.

    Propagate the URDF's fixed-axis roll, pitch, and yaw rotations through the
    kinematic tree for three configurations. A fixed joint contributes only
    its URDF origin transform.

    Args:
        model: Compiled D1 Max scene with the nominal keyframe.
        source: Original D1 Max URDF with parents listed before their children.

    Returns:
        The number of poses checked and the maximum position, rotation, and
        joint axis errors.

    Raises:
        AssertionError: If a pose or joint axis error exceeds the tolerance.
    """
    data = mujoco.MjData(model)
    rng = np.random.default_rng(0)
    max_position_error = max_rotation_error = max_axis_error = 0.0
    joints = source.findall("joint")
    moving_joints = source.findall("joint[@type!='fixed']")
    for pose_index in range(3):
        mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
        if pose_index == 0:
            data.qpos[7:] = 0
        elif pose_index == 2:
            data.qpos[3:7] = [np.cos(0.15), 0, 0, np.sin(0.15)]
            for joint in moving_joints:
                name = joint.attrib["name"]
                data.qpos[model.joint(name).qposadr[0]] += rng.uniform(-0.15, 0.15)
        mujoco.mj_forward(model, data)
        poses = {"BASE_LINK": (data.qpos[:3].copy(), quaternion_matrix(data.qpos[3:7]))}
        for original in joints:
            name = original.attrib["name"]
            parent_name = original.find("parent").attrib["link"]
            child_name = original.find("child").attrib["link"]
            parent_position, parent_rotation = poses[parent_name]
            origin = original.find("origin").attrib
            offset = np.fromstring(origin["xyz"], sep=" ")
            roll, pitch, yaw = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
            local_rotation = rotation([0, 0, 1], yaw) @ rotation([0, 1, 0], pitch) @ rotation([1, 0, 0], roll)
            world_position = parent_position + parent_rotation @ offset
            world_rotation = parent_rotation @ local_rotation
            if original.attrib["type"] != "fixed":
                joint = model.joint(name)
                axis = np.fromstring(original.find("axis").attrib["xyz"], sep=" ")
                joint_rotation = rotation(axis, data.qpos[joint.qposadr[0]])
                world_axis = world_rotation @ axis
                axis_error = float(np.max(np.abs(data.xaxis[joint.id] - world_axis)))
                max_axis_error = max(max_axis_error, axis_error)
                world_rotation = world_rotation @ joint_rotation
            body_id = model.body(child_name).id
            max_position_error = max(max_position_error, float(np.max(np.abs(data.xpos[body_id] - world_position))))
            max_rotation_error = max(max_rotation_error, float(np.max(np.abs(data.xmat[body_id].reshape(3, 3) - world_rotation))))
            poses[child_name] = (world_position, world_rotation)
    assert max_position_error < 1e-8 and max_rotation_error < 1e-8 and max_axis_error < 1e-8
    return {"poses_checked": 3, "max_position_error_m": max_position_error,
            "max_rotation_matrix_error": max_rotation_error, "max_axis_error": max_axis_error}


def check_standing(model):
    """Check the shared stance against the flat floor using MuJoCo collision distances."""
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("standing").id)
    mujoco.mj_forward(model, data)
    floor = model.geom("ground").id
    gaps = {}
    for leg in ("FAR", "FBL", "RAR", "RBL"):
        wheel = model.geom(f"{leg}_FOOT_LINK_collision")
        gaps[leg] = mujoco.mj_geomDistance(model, data, floor, wheel.id, 1.0, None)
    # The vendor meshes differ slightly. Place the lowest rim exactly at zero.
    assert abs(min(gaps.values())) < 1e-8 and max(gaps.values()) < 1e-4, gaps
    assert all(c.dist >= -1e-8 for c in data.contact), "The standing pose has a penetration."
    return {"base_height_m": float(data.qpos[2]), "tire_clearances_m": gaps}


def check_actuators(model_dir, source):
    """Verify torque directions, effort saturation, and the joint limits.

    Args:
        model_dir: Directory containing the generated robot XML and meshes.
        source: Original D1 Max URDF supplying the joint and effort limits.

    Returns:
        Per-joint measurements in radians per second and newton-meters.

    Raises:
        AssertionError: If an actuator or joint fails one of the checks.
    """
    # Fix the base and disable gravity and contacts to isolate actuator response.
    robot = ET.parse(model_dir / "robot.xml").getroot()
    robot.find("worldbody/body").remove(robot.find("worldbody/body/freejoint"))
    robot.remove(robot.find("keyframe"))
    robot.find("compiler").set("meshdir", str(model_dir / "meshes"))
    model = mujoco.MjModel.from_xml_string(ET.tostring(robot, encoding="unicode"))
    model.opt.gravity[:] = 0
    model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    data = mujoco.MjData(model)
    results = []
    for original in source.findall("joint[@type!='fixed']"):
        name = original.attrib["name"]
        joint = model.joint(name)
        actuator = model.actuator(name.replace("_JOINT", "_MOTOR"))
        effort = float(original.find("limit").attrib["effort"])
        velocities = []
        for sign in (1, -1):
            mujoco.mj_resetData(model, data)
            data.ctrl[actuator.id] = sign
            mujoco.mj_step(model, data, nstep=8)
            velocity = float(data.qvel[joint.dofadr[0]])
            assert sign * velocity > 0, (name, sign, velocity)
            velocities.append(velocity)
        mujoco.mj_resetData(model, data)
        data.ctrl[actuator.id] = 2 * effort
        mujoco.mj_forward(model, data)
        assert abs(data.actuator_force[actuator.id] - effort) < 1e-9, name
        continuous = name.endswith("_FOOT_JOINT")
        if continuous:
            assert not joint.limited[0]
            for angle in (-6 * np.pi, 6 * np.pi):
                mujoco.mj_resetData(model, data)
                data.qpos[joint.qposadr[0]] = angle
                mujoco.mj_forward(model, data)
                assert np.isfinite(data.qpos).all() and data.nefc == 0
        else:
            limits = original.find("limit").attrib
            np.testing.assert_allclose(joint.range, [float(limits["lower"]), float(limits["upper"])], atol=1e-12)
        results.append({"joint": name, "positive_torque_velocity_rad_s": velocities[0],
                        "negative_torque_velocity_rad_s": velocities[1], "torque_limit_nm": effort,
                        "continuous": continuous})
    return results


@contextmanager
def video_writer(path, width, height, fps):
    """Stream RGB frames to FFmpeg and close the encoder on context exit.

    Args:
        path: Output MP4 path. An existing file at this path may be overwritten.
        width: Frame width in pixels, even for YUV 4:2:0 output.
        height: Frame height in pixels, even for YUV 4:2:0 output.
        fps: Video frame rate in frames per second.

    Yields:
        A function accepting a uint8 RGB array of shape (height, width, 3).

    Raises:
        FileNotFoundError: If FFmpeg is unavailable.
        RuntimeError: If FFmpeg reports an encoding failure.
    """
    process = subprocess.Popen([
        "ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
        "-s", f"{width}x{height}", "-r", str(fps), "-i", "-", "-an", "-c:v", "libx264",
        "-threads", "2", "-crf", "23", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path),
    ], stdin=subprocess.PIPE, stderr=subprocess.PIPE)
    try:
        yield lambda pixels: process.stdin.write(pixels.tobytes())
        process.stdin.close()
        errors = process.stderr.read().decode()
        if process.wait() != 0:
            raise RuntimeError(errors)
    except BaseException:
        if process.poll() is None:
            process.kill()
            process.wait()
        raise
    finally:
        process.stderr.close()


def caption(pixels, text):
    """Return an RGB array with a title banner over the original frame."""
    picture = Image.fromarray(pixels)
    draw = ImageDraw.Draw(picture)
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 17)
    except OSError:
        font = ImageFont.load_default()
    draw.rectangle((0, 0, picture.width, 34), fill=(20, 25, 32))
    draw.text((10, 7), text, fill="white", font=font)
    return np.asarray(picture)


def camera(height=0.3):
    """Create the standard inspection camera aimed at a world Z height in meters."""
    view = mujoco.MjvCamera()
    view.lookat[:] = [0, 0, height]
    view.distance = 1.9
    view.azimuth = 135
    view.elevation = -22
    return view


def save_views_and_sweep(model, output_dir, videos):
    """Render the nominal pose, collision proxies, and optional joint sweep.

    Args:
        model: Compiled D1 Max scene with the nominal keyframe.
        output_dir: Existing directory for the PNG and MP4 outputs.
        videos: Whether to record a video of each joint moving in isolation.

    Raises:
        AssertionError: If the nominal pose already has active contacts.
    """
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    assert data.ncon == 0, "Unexpected contacts in the nominal pose."
    visual = mujoco.MjvOption()
    visual.geomgroup[3] = 0
    with mujoco.Renderer(model, height=720, width=960) as renderer:
        renderer.update_scene(data, camera=camera(), scene_option=visual)
        iio.imwrite(output_dir / "home.png", caption(renderer.render(), "D1 Max | nominal pose (kinematic)"))
        visual.geomgroup[1] = 0
        visual.geomgroup[3] = 1
        renderer.update_scene(data, camera=camera(), scene_option=visual)
        iio.imwrite(output_dir / "collision_geometry.png", caption(renderer.render(), "D1 Max | collision proxies"))
    if not videos:
        return
    home = data.qpos.copy()
    home[2] += 0.20
    with mujoco.Renderer(model, height=480, width=640) as renderer, video_writer(output_dir / "joint_sweep.mp4", 640, 480, 25) as write:
        for joint_id in range(1, model.njnt):
            name = model.joint(joint_id).name
            index = model.jnt_qposadr[joint_id]
            for frame in range(25):
                phase = frame / 24
                delta = 4 * np.pi * phase if name.endswith("_FOOT_JOINT") else 0.22 * np.sin(2 * np.pi * phase)
                data.qpos[:] = home
                data.qpos[index] += delta
                mujoco.mj_forward(model, data)
                renderer.update_scene(data, camera=camera(0.48))
                write(caption(renderer.render(), f"KINEMATIC | {name} | {data.qpos[index]:+.2f} rad"))


def check_drop_and_reset(model, output_dir, videos):
    """Check passive ground contact, settling, and repeatability after reset.

    Enable energy tracking on the supplied model to check the settled
    kinetic energy.

    Args:
        model: Compiled D1 Max scene with a ground geom and drop keyframe.
        output_dir: Existing directory for the optional drop video.
        videos: Whether to record the passive drop.

    Returns:
        Contact, settling, and reset replay measurements.

    Raises:
        AssertionError: If the drop or reset replay fails a validation check.
    """
    data = mujoco.MjData(model)
    key_id = model.key("drop").id
    mujoco.mj_resetDataKeyframe(model, data, key_id)
    mujoco.mj_forward(model, data)
    assert data.ncon == 0
    model.opt.enableflags |= mujoco.mjtEnableBit.mjENBL_ENERGY
    ground_id = model.geom("ground").id
    steps = round(6 / model.opt.timestep)
    ground_penetration = self_penetration = 0.0
    ground_pairs = set()
    support = []
    states = []
    first_contact_time = None
    force = np.empty(6)
    interval = round(1 / (25 * model.opt.timestep))

    def advance(frame_callback=None):
        """Advance the drop and collect contact forces and replay states.

        Args:
            frame_callback: Optional function called without arguments at
                the video sampling interval.
        """
        nonlocal ground_penetration, self_penetration, first_contact_time
        for step in range(steps):
            mujoco.mj_step(model, data)
            assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()
            normal_force = 0.0
            for contact_id, contact in enumerate(data.contact):
                if ground_id in (contact.geom1, contact.geom2):
                    ground_penetration = max(ground_penetration, -float(contact.dist))
                    other = int(contact.geom2 if contact.geom1 == ground_id else contact.geom1)
                    ground_pairs.add(model.geom(other).name)
                    first_contact_time = float(data.time) if first_contact_time is None else first_contact_time
                    mujoco.mj_contactForce(model, data, contact_id, force)
                    normal_force += force[0]
                else:
                    self_penetration = max(self_penetration, -float(contact.dist))
            if step >= steps - round(0.5 / model.opt.timestep):
                support.append(normal_force)
            if step < 100:
                states.append(data.qpos.copy())
            if frame_callback is not None and step % interval == 0:
                frame_callback()

    if videos:
        with mujoco.Renderer(model, height=480, width=640) as renderer, video_writer(output_dir / "passive_drop.mp4", 640, 480, 25) as write:

            def render():
                """Render the current drop state and append it to the video."""
                renderer.update_scene(data, camera=camera())
                write(caption(renderer.render(), f"PASSIVE DROP | zero torque | t={data.time:.2f}s"))

            advance(render)
    else:
        advance()
    assert first_contact_time is not None and data.ncon > 0, "The drop must reach the ground and end with active contacts."
    assert ground_penetration < 0.01, f"Excessive ground penetration ({ground_penetration} m)."
    assert self_penetration < 0.01, f"Excessive penetration between robot links ({self_penetration} m)."
    assert all(warning.number == 0 for warning in data.warning), "MuJoCo reported numerical warnings."
    mujoco.mj_forward(model, data)
    kinetic = float(data.energy[1])
    assert kinetic < 0.05, f"Kinetic energy did not settle after the drop ({kinetic} J)."
    expected_support = float(model.body_mass.sum() * abs(model.opt.gravity[2]))
    assert abs(np.mean(support) / expected_support - 1) < 0.05
    result = {"seconds": float(data.time), "first_ground_contact_s": first_contact_time,
              "max_ground_penetration_m": ground_penetration, "max_self_penetration_m": self_penetration,
              "final_kinetic_energy_j": kinetic, "final_base_height_m": float(data.qpos[2]),
              "mean_ground_support_n": float(np.mean(support)), "expected_weight_n": expected_support,
              "ground_contact_geometries": sorted(ground_pairs), "numerical_warnings": [int(w.number) for w in data.warning]}
    mujoco.mj_resetDataKeyframe(model, data, key_id)
    np.testing.assert_allclose(data.qpos, model.key_qpos[key_id], atol=1e-12)
    assert data.time == 0 and not np.any(data.qvel) and not np.any(data.ctrl)
    maximum_reset_error = 0.0
    for expected in states:
        mujoco.mj_step(model, data)
        maximum_reset_error = max(maximum_reset_error, float(np.max(np.abs(data.qpos - expected))))
    assert maximum_reset_error < 1e-10
    result["reset_replay_max_qpos_error"] = maximum_reset_error
    return result


def main():
    """Validate the generated scene and write its report and render outputs."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, help="Use a local URDF ZIP instead of the official cache entry.")
    parser.add_argument("--model-dir", type=Path, default=ROOT / "sim/robots/d1_max")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "results/d1_max")
    parser.add_argument("--no-video", action="store_true")
    args = parser.parse_args()
    model_dir = args.model_dir.resolve()
    try:
        archive_path, archive_checksum = resolve_archive(args.archive)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    if not (model_dir / "scene.xml").is_file():
        parser.error("Run python scripts/d1_max/build_d1_model.py to generate the robot description and scene.")
    manifest_path = model_dir / "manifest.json"
    if manifest_path.is_file():
        manifest = json.loads(manifest_path.read_text())
        if manifest.get("archive_sha256", archive_checksum) != archive_checksum:
            parser.error("The scene was built from a different URDF archive. Rebuild it using the same archive.")
    args.output_dir.mkdir(parents=True, exist_ok=True)
    start = time.monotonic()
    with ZipFile(archive_path) as archive:
        source = ET.fromstring(archive.read(source_urdf_member(archive)))
    model = mujoco.MjModel.from_xml_path(str(model_dir / "scene.xml"))
    report = {"checked_at": datetime.now(timezone.utc).isoformat(), "mujoco_version": mujoco.__version__,
              "archive_sha256": archive_checksum}
    report["source_parameters"] = check_source_parameters(model, source)
    print("Source parameters: passed", flush=True)
    report["kinematics"] = check_kinematics(model, source)
    print("URDF forward kinematics: passed", flush=True)
    report["standing"] = check_standing(model)
    print("Standing pose and tire clearances: passed", flush=True)
    report["actuators"] = check_actuators(model_dir, source)
    print("16 actuator directions, saturation and wheel limits: passed", flush=True)
    save_views_and_sweep(model, args.output_dir, not args.no_video)
    report["passive_drop"] = check_drop_and_reset(model, args.output_dir, not args.no_video)
    report["elapsed_seconds"] = time.monotonic() - start
    report["status"] = "passed"
    (args.output_dir / "validation.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(report["passive_drop"], indent=2))
    print(f"All checks passed; artifacts: {args.output_dir}")


if __name__ == "__main__":
    main()
