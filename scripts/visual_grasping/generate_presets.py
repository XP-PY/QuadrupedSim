"""Build balanced object-frame grasps from CAD geometry and isolated MuJoCo lift tests."""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
import trimesh
import yaml

from grasp_editor.geometry import CATALOG, MESHES, TOOL, TOOL_ID, Clearance, model
from visual_grasping.configuration import SCENE_ROOT
from visual_grasping.evaluation.protocol import mesh_key
from visual_grasping.evaluation.reporting import write_json, write_rows
from visual_grasping.interfaces import GraspCandidate
from visual_grasping.perception.grasp_generation.preset import tcp_pose, validate_library
from visual_grasping.perception.target_tracking import TargetPose
from visual_grasping.planning_execution.candidate_checks import lowest_finger_z
from visual_grasping.planning_execution.preset_refinement import ContactCheck
from visual_grasping.tool_geometry import gap_for_position, position_for_gap

SECTORS = 24
APPROACH = 0.07


def scene_for(key):
    """Locate the same collision geometry used by the physical benchmark."""
    if key.startswith(("gso_", "robosuite_")):
        name = key.split("_", 1)[1]
        group = ("nova5_tabletop/generated/gso_tabletop" if key.startswith("gso_")
                 else "robosuite_pick_place/generated/robosuite_pick_place")
        for path in sorted((SCENE_ROOT / group).glob("*.xml")):
            if ET.parse(path).find(f"worldbody/body[@name='{name}']") is not None:
                return path, name
        raise FileNotFoundError(f"Build the benchmark containing {key} first.")
    return CATALOG[key], key


def isolated_model(key):
    """Retain one free object and the original driven jaw linkage on a prescribed wrist."""
    path, name = scene_for(key)
    scene = ET.parse(path).getroot()
    root = ET.Element("mujoco")
    option = scene.find("option")
    if option is not None:
        root.append(option)
    ET.SubElement(root, "compiler", angle="radian")
    assets = ET.SubElement(root, "asset")
    world = ET.SubElement(root, "worldbody")
    ET.SubElement(world, "geom", type="plane", size="1 1 0.02", name="support")
    wrist = ET.SubElement(world, "body", name="wrist", gravcomp="1")
    ET.SubElement(wrist, "freejoint", name="motion")
    ET.SubElement(wrist, "inertial", pos="0 0 0", mass="5", diaginertia=".1 .1 .1")
    wrist.append(deepcopy(scene.find(".//body[@name='gripper_mount']")))
    target = deepcopy(scene.find(f"worldbody/body[@name='{name}']"))
    target.set("pos", "0 0 " + target.get("pos").split()[2])
    world.append(target)
    for body in world.iter("body"):
        for geom in body.findall("geom"):
            if geom.get("contype") == geom.get("conaffinity") == "0":
                body.remove(geom)
                continue
            geom.attrib.pop("material", None)
    for mesh in sorted({g.get("mesh") for g in world.iter("geom") if g.get("mesh")}):
        item = deepcopy(scene.find(f"asset/mesh[@name='{mesh}']"))
        item.set("file", str((path.parent / item.get("file")).resolve()))
        assets.append(item)
    root.append(scene.find("equality"))
    ET.SubElement(root, "actuator").append(scene.find("actuator/position[@name='gripper_close']"))
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode")), name


class LiftTest:
    """Prescribe wrist motion while the object moves only under contact and gravity."""

    def __init__(self, key, inverted=False):
        """Cache addresses and the settled object height for the isolated test."""
        m, name = isolated_model(key)
        self.m = m
        self.d = d = mj.MjData(m)
        self.jaw = m.jnt_qposadr[m.joint("left_finger_joint").id]
        self.target = m.body(name).id
        self.pads = {m.geom(g).id for g in ("left_pad", "right_pad")}
        self.links = [(m.jnt_qposadr[m.joint(j.get("joint1")).id],
                       np.fromstring(j.get("polycoef"), sep=" "))
                      for j in ET.parse(scene_for(key)[0]).findall("equality/joint")
                      if j.get("joint2") == "left_finger_joint"]
        if inverted:
            j = m.jnt_qposadr[m.body(name).jntadr[0]]
            d.qpos[j+3:j+7] = [0., 1., 0., 0.]
        d.qpos[2] = 1.
        mj.mj_step(m, d, nstep=125)
        self.start = d.qpos.copy()
        self.height = d.xpos[self.target, 2]

    def check(self, pose, gap):
        """Close on the free object and lift by 100 mm, rejecting unstable or one-sided holds."""
        m, d = self.m, self.d
        mj.mj_resetData(m, d)
        d.qpos[:] = self.start
        d.qpos[self.jaw] = d.ctrl[0] = q = position_for_gap(TOOL, gap)
        for addr, coeff in self.links:
            d.qpos[addr] = np.polynomial.polynomial.polyval(q, coeff)
        wrist = pose[:3, 3] - pose[:3, :3] @ TOOL["flange_to_tcp_m"]
        wrist[2] += self.height
        quat = np.roll(Rotation.from_matrix(pose[:3, :3]).as_quat(), 1)
        # Limit the actuator preload and let contact determine the actual finger gap.
        for i in range(360):
            lift = np.clip((i - 175) / 140., 0., 1.)
            d.qpos[:3] = wrist
            d.qpos[2] += 0.1 * lift * lift * (3 - 2 * lift)
            d.qpos[3:7] = quat
            d.qvel[:6] = 0
            d.qvel[2] = 0.6 * lift * (1 - lift) / (140 * m.opt.timestep)
            if i < 165:
                d.ctrl[0] = min(m.actuator_ctrlrange[0, 1], q + 0.008 * i, d.qpos[self.jaw] + .075)
            mj.mj_step(m, d)
            if i == 155 and gap_for_position(TOOL, d.qpos[self.jaw]) < .003:
                return None
            if i in (235, 290, 335, 359):
                pairs = d.contact.geom
                ids = np.unique(pairs[np.any(m.geom_bodyid[pairs] == self.target, axis=1)])
                if not self.pads.issubset(ids):
                    return None
        delta = d.xpos[self.target] - [0., 0., self.height + .1]
        error = np.linalg.norm(delta)
        if error > .015 or gap_for_position(TOOL, d.qpos[self.jaw]) < .003:
            return None
        return float(error)


def orientations(azimuth, tilt, yaw):
    """Tilt the approach toward a sector and project the jaw axis into its normal plane."""
    radial = np.array([np.cos(azimuth), np.sin(azimuth), 0.])
    z = -np.sin(tilt) * radial - [0., 0., np.cos(tilt)]
    x = np.array([np.cos(yaw), np.sin(yaw), 0.])
    x -= z * (x @ z)
    x /= np.linalg.norm(x)
    return np.column_stack((x, np.cross(z, x), z))


def proposal(points, rotation, anchor, floor, height):
    """Fit the opening to the portion of the object crossing the two pads."""
    tcp = np.eye(4)
    tcp[:3, :3] = rotation
    tcp[:3, 3] = anchor
    tcp[2, 3] = floor + height
    for _ in range(2):
        local = (points - tcp[:3, 3]) @ rotation
        region = local[(np.abs(local[:, 1]) < .022) & (local[:, 2] < .018)]
        if len(region) < 6:
            return None
        left, right = np.min(region[:, 0]), np.max(region[:, 0])
        width = right - left
        if not .008 < width < .117:
            return None
        gap = min(.12, float(np.ceil((width + .009) / .005) * .005))
        tcp[:3, 3] += rotation[:, 0] * ((left + right) / 2)
        tcp[2, 3] += max(0., floor + .0028 - lowest_finger_z(tcp, gap, TOOL))
    return tcp, gap


def options(mesh, points, sector, rng):
    """Sweep distinct wrist inclinations, jaw directions and contact heights in one sector."""
    phi = np.deg2rad(360 * sector / SECTORS)
    width, depth, height = mesh.extents
    floor = mesh.bounds[0, 2]
    short = 0. if width < depth else np.pi / 2
    tangent = phi + np.pi / 2
    max_tilt = np.clip((height - .013) * 340., 1.8, 36.)
    middle = mesh.bounds.mean(axis=0)
    # On a through-hole, put one pad inside the ring and one outside.
    radii = np.linalg.norm(points[:, :2] - middle[:2], axis=1)
    if radii.min() > .032:
        for tilt in (4., 2., 1., 6.):
            for opening in (.050, .055, .045, .060):
                tcp = np.eye(4)
                tcp[:3, :3] = orientations(phi, np.deg2rad(tilt), phi)
                tcp[:2, 3] = middle[:2] + .46 * (radii.max() + radii.min()) * np.array([np.cos(phi), np.sin(phi)])
                tcp[2, 3] = floor + .003 - lowest_finger_z(tcp, opening, TOOL)
                yield tcp, opening
    # Close across the shorter dimension for long objects. Round objects
    # can use the whole azimuth range without changing the contact width.
    for i in range(160):
        if i == 0:
            yaw = tangent if abs(width - depth) < .008 else short
            tilt = min(max_tilt * .78, 22.)
            anchor = middle.copy()
            if height < .024:
                # Spread contact along the wrapper while preserving a shallow descent.
                anchor[:2] += .10 * mesh.extents[:2] * [np.cos(phi), np.sin(phi)]
            z = max(.020, height - .048, height * .48)
        else:
            yaw = [short, tangent, short + np.pi / 2, phi, short][i % 5]
            yaw += rng.uniform(-.18, .18) if i % 3 else 0.
            tilt = max_tilt * rng.uniform(.08, 1.)
            anchor = middle + rng.uniform(-1, 1, 3) * mesh.extents * [0.25, 0.25, 0]
            z = max(.019, height - rng.uniform(.018, .075))
        rotation = orientations(phi, np.deg2rad(tilt), yaw)
        if (sector + i) % 2:
            rotation[:, :2] *= -1
        fitted = proposal(points, rotation, anchor, floor, z)
        if fitted is not None:
            yield fitted


def perturbations(sim, pose, gap, offsets):
    """Count successful lifts under XYZ (mm) and yaw (degree) errors in the test frame."""
    count = 0
    for x, y, z, yaw in offsets:
        varied = pose.copy()
        varied[:3, 3] += np.array([x, y, z]) / 1000.
        varied[:3, :3] = Rotation.from_euler("z", yaw, degrees=True).as_matrix() @ pose[:3, :3]
        count += sim.check(varied, gap) is not None
    return count


def generate(key, output):
    """Validate each wrist sector against the actual CAD and an isolated contact test."""
    mesh = model(key, Path("."))
    clearance = Clearance(mesh)
    seed = TargetPose(0, "object", "mesh", np.eye(4))
    check = ContactCheck(MESHES[key], CATALOG[key], TOOL, seed)
    rows, metrics = [], []
    rejects = Counter()
    probes = [(2, 0, 1, 2), (-2, 0, -1, -2), (0, 2, -1, 2), (0, -2, 1, -2)]
    # A symmetric can or carton can register upside down. Check the second
    # end in an inverted fixture and map each TCP back to the original CAD.
    faces = (False, True) if key in {"robosuite_can", "robosuite_cereal"} else (False,)
    for inverted in faces:
        transform = np.diag([1., -1., -1., 1.]) if inverted else np.eye(4)
        shape = mesh.copy().apply_transform(transform)
        points, _ = trimesh.sample.sample_surface(shape, 4000, seed=42)
        points = np.concatenate([points, shape.vertices])
        sim = LiftTest(key, inverted)
        for sector in range(SECTORS):
            rng = np.random.default_rng(1042 + sector)
            best = None
            trials = 0
            for pose, gap in options(shape, points, sector, rng):
                local = transform @ pose
                row = dict(position_m=local[:3, 3].tolist(),
                           quaternion_xyzw=Rotation.from_matrix(local[:3, :3]).as_quat().tolist(),
                           opening_m=gap, approach_m=APPROACH, source="axes", score=0.)
                if clearance.blocked(row):
                    rejects["open"] += 1
                    continue
                candidate = GraspCandidate(local, "object", 0, 0., gap, "preset", APPROACH)
                if not check.feasible(candidate):
                    rejects["pads"] += 1
                    continue
                error = sim.check(pose, gap)
                if error is None:
                    rejects["lift"] += 1
                    continue
                trials += 1
                passed = perturbations(sim, pose, gap, probes)
                tilt = float(np.rad2deg(np.arccos(np.clip(-pose[2, 2], -1, 1))))
                row["score"] = float(.20 * passed + .20 * (1 - error / .015) - tilt / 1000.)
                # Inverting the test fixture reverses azimuth in the original CAD frame.
                cad_sector = (-sector) % SECTORS if inverted else sector
                info = dict(object=key, inverted=inverted, sector=cad_sector,
                            azimuth_deg=360 * cad_sector / SECTORS,
                            tilt_deg=tilt, gap_mm=1000*gap, lift_error_mm=1000*error, perturbed_pass=passed)
                if best is None or row["score"] > best[0]["score"]:
                    best = row, info
                if passed == 4 or trials >= 4:
                    break
            if best is None:
                raise ValueError(f"No valid grasp for {key} sector {sector}, inverted={inverted}.")
            # Evaluate the saved pose with independent offsets only after selecting it.
            holdout = np.random.default_rng(20261218 + sector).uniform(-1., 1., (4, 4))
            best[1]["holdout_pass"] = perturbations(
                sim, transform @ tcp_pose(best[0], TOOL), best[0]["opening_m"], holdout * [2., 2., 1., 2.]
            )
            rows.append(best[0])
            metrics.append(best[1])
    for priority, i in enumerate(sorted(range(len(rows)), key=lambda i: -rows[i]["score"]), 1):
        rows[i]["priority"] = metrics[i]["priority"] = priority
    rows.sort(key=lambda r: r["priority"])
    metrics.sort(key=lambda r: r["priority"])
    data = dict(version=1, frame="object", object_id=key, gripper=TOOL_ID, grasps=rows)
    validate_library(data, key, TOOL)
    (output / (key + ".yaml")).write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    write_json(output / (key + ".json"), metrics)
    print(key, len(rows), dict(rejects), flush=True)
    return len(rows)


def main():
    """Generate the catalog in a new staging directory without overwriting a library."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path, help="New staging directory.")
    parser.add_argument("--workers", type=int, default=4, help="Parallel CPU processes.")
    parser.add_argument("--objects", nargs="+", choices=sorted(CATALOG), metavar="KEY",
                        help="Restrict generation to specific CAD keys. Default: the complete catalog.")
    args = parser.parse_args()
    if not TOOL.get("link_radius_m"):
        parser.error("Build the desktop scene with the CTAG2F120D assembly first.")
    if args.workers < 1:
        parser.error("Expected a positive worker count.")
    if args.objects is None:
        for manifest in Path("sim/objects").glob("*/manifest.yaml"):
            assets = yaml.safe_load(manifest.read_text(encoding="utf-8"))["objects"]
            missing = [key for key in assets if mesh_key(manifest.parent.name, key) not in CATALOG]
            if missing:
                parser.error(f"Prepare all assets from {manifest} first. Missing: {', '.join(missing)}")
    if args.output.exists():
        parser.error("Choose a new staging directory to preserve existing grasps.")
    args.output.mkdir(parents=True, exist_ok=False)
    keys = sorted(set(args.objects or CATALOG))
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        tasks = [pool.submit(generate, key, args.output) for key in keys]
        counts = [task.result() for task in tasks]
    summary = []
    for key in keys:
        summary.extend(json.loads((args.output / (key + ".json")).read_text(encoding="utf-8")))
    write_rows(args.output / "checks.csv", summary)
    if min(counts) < SECTORS:
        raise SystemExit("Some azimuths failed the lift check. Keep the output for diagnosis.")


if __name__ == "__main__":
    main()
