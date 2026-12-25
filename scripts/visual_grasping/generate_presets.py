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
from visual_grasping.perception.grasp_generation.preset import validate_library
from visual_grasping.perception.target_tracking import TargetPose
from visual_grasping.planning_execution.preset_refinement import ContactCheck
from visual_grasping.tool_geometry import gap_for_position

MIN_GRASPS = 20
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
    option = deepcopy(option) if option is not None else ET.Element("option")
    option.set("timestep", "0.001")
    root.append(option)
    ET.SubElement(root, "compiler", angle="radian")
    assets = ET.SubElement(root, "asset")
    world = ET.SubElement(root, "worldbody")
    wrist = ET.SubElement(world, "body", name="wrist", gravcomp="1")
    ET.SubElement(wrist, "freejoint", name="motion")
    ET.SubElement(wrist, "inertial", pos="0 0 0", mass="5", diaginertia=".1 .1 .1")
    wrist.append(deepcopy(scene.find(".//body[@name='gripper_mount']")))
    target = deepcopy(scene.find(f"worldbody/body[@name='{name}']"))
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
    """Test an arbitrary object orientation without resting the CAD on a fictitious face."""

    def __init__(self, key):
        """Cache the free wrist, free object and contact IDs for one CAD."""
        self.m, name = isolated_model(key)
        self.d = mj.MjData(self.m)
        self.jaw = self.m.jnt_qposadr[self.m.joint("left_finger_joint").id]
        self.target = self.m.body(name).id
        self.address = self.m.jnt_qposadr[self.m.body(name).jntadr[0]]
        self.pads = {self.m.geom(g).id for g in ("left_pad", "right_pad")}

    def check(self, pose):
        """Close in zero gravity, then lift the unsupported object against full gravity.

        The wrist is prescribed. The object's free joint is initialized once and
        is never driven. Gravity points along the approach axis in CAD coordinates,
        equivalent to presenting that face upward in a fixture.
        """
        m, d = self.m, self.d
        mj.mj_resetData(m, d)
        d.qpos[self.address:self.address + 7] = [0., 0., 0., 1., 0., 0., 0.]
        wrist = pose[:3, 3] - pose[:3, :3] @ TOOL["flange_to_tcp_m"]
        quat = np.roll(Rotation.from_matrix(pose[:3, :3]).as_quat(), 1)
        axis = -pose[:3, 2]
        dt = m.opt.timestep
        m.opt.gravity[:] = 0.
        limit = m.actuator_ctrlrange[0, 1]
        close, rise, hold = (round(seconds / dt) for seconds in (.60, .34, .12))
        samples = (close + rise // 3, close + 2 * rise // 3, close + rise, close + rise + hold - 1)
        for i in range(close + rise + hold):
            if i == close:
                if gap_for_position(TOOL, d.qpos[self.jaw]) < .003:
                    return None
                m.opt.gravity[:] = -9.81 * axis
            u = min(1., max(0., (i - close) / rise))
            d.qpos[:3] = wrist + axis * (.1 * u * u * (3 - 2 * u))
            d.qpos[3:7] = quat
            d.qvel[:3] = axis * (.6 * u * (1 - u) / (rise * dt))
            d.qvel[3:6] = 0
            if i < close:
                d.ctrl[0] = min(limit, 2. * dt * i, d.qpos[self.jaw] + .075)
            mj.mj_step(m, d)
            if i in samples:
                pairs = d.contact.geom
                ids = np.unique(pairs[np.any(m.geom_bodyid[pairs] == self.target, axis=1)])
                if not self.pads.issubset(ids):
                    return None
        error = np.linalg.norm(d.xpos[self.target] - .1 * axis)
        if error > .015 or gap_for_position(TOOL, d.qpos[self.jaw]) < .003:
            return None
        return float(error)


def directions():
    """Cover the sphere and add shallow tilts equally around all six CAD face normals."""
    vertices = list(trimesh.creation.icosphere(subdivisions=1).vertices)
    axes = np.vstack([np.eye(3), -np.eye(3)])
    angle = np.deg2rad(10.)
    for face in axes:
        for tangent in axes:
            if not face @ tangent:
                vertices.append(np.cos(angle) * face + np.sin(angle) * tangent)
    return np.array(sorted(vertices, key=lambda v: (-v[2], v[0], v[1])))


def orientations(outward):
    """Project CAD axes into the grasp plane and add intermediate closing directions."""
    z = -outward
    basis = np.eye(3)
    first = basis[np.argmin(abs(z))]
    x = first - z * (first @ z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    angles = [np.arctan2(axis @ y, axis @ x) for axis in basis if abs(axis @ z) < .99]
    angles.extend(np.deg2rad([0, 90, 45, 135, 22.5, 112.5, 67.5, 157.5]))
    seen = []
    for angle in angles:
        closing = np.cos(angle) * x + np.sin(angle) * y
        if any(abs(a @ closing) > .998 for a in seen):
            continue
        seen.append(closing)
        yield np.column_stack([closing, np.cross(z, closing), z])


def face_clearance(pose, points, outward):
    """Reserve support clearance when the opposite CAD face rests on a plane."""
    axis = np.argmax(abs(outward))
    if abs(outward[axis]) < .98:
        return pose
    normal = np.eye(3)[axis] * np.sign(outward[axis])
    extent = np.abs(normal @ pose[:3, :3]) @ np.array([
        TOOL["max_gap_m"] / 2 + TOOL["finger_width_m"],
        TOOL["finger_span_m"] / 2, TOOL["finger_depth_m"] / 2,
    ])
    center = pose[:3, 3] + pose[:3, :3] @ (TOOL["finger_sweep_center_m"] - TOOL["mount_tcp_m"])
    height = normal @ center - extent - np.min(points[:, axis] * normal[axis])
    pose[:3, 3] += max(0., .003 - height) * normal
    return pose


def proposals(points, outward, *, reserve_support=True):
    """Sample contact depth and position along the body independently of jaw azimuth."""
    frames = []
    for rotation in orientations(outward):
        local = points @ rotation
        low, high = local.min(axis=0), local.max(axis=0)
        frames.append((rotation, local, low, high))
    # A through-hole can admit one finger inside the ring at full opening.
    if np.min(np.linalg.norm(frames[0][1][:, :2], axis=1)) > .030:
        for sign in (1., -1.):
            for rotation, local, low, high in frames:
                radius = np.linalg.norm(local[:, :2], axis=1)
                pose = np.eye(4)
                pose[:3, :3] = rotation
                pose[:3, 3] = rotation[:, 0] * sign * (radius.min() + radius.max()) / 2
                yield face_clearance(pose, points, outward) if reserve_support else pose
    # Try both ends of an elongated object as well as its center. The axial
    # coordinate is measured inward from the visible surface at that slice.
    for offset, depth in ((0., .031), (0., .049), (-.25, .035), (.25, .035),
                          (0., .018), (-.15, .054), (.15, .054), (0., .070)):
        for rotation, local, low, high in frames:
            y = (low[1] + high[1]) / 2 + offset * (high[1] - low[1])
            strip = local[np.abs(local[:, 1] - y) <= TOOL["finger_span_m"] / 2]
            if len(strip) < 5:
                continue
            front, back = strip[:, 2].min(), strip[:, 2].max()
            z = min(front + depth, back - .020)
            if offset == 0 and depth == .031:
                z = min(z, .5 * (front + back))
            region = strip[strip[:, 2] < z + .017]
            if len(region) < 4:
                continue
            a, b = region[:, 0].min(), region[:, 0].max()
            if not .006 < b - a < TOOL["max_gap_m"] - .001:
                continue
            pose = np.eye(4)
            pose[:3, :3] = rotation
            pose[:3, 3] = rotation @ [(a + b) / 2, y, z]
            yield face_clearance(pose, points, outward) if reserve_support else pose


def body_offsets(points, outward):
    """Offer grips along both ends of long bodies with a transverse closing axis."""
    lengths = np.ptp(points, axis=0)
    axis = np.argmax(lengths)
    if lengths[axis] < .07 or abs(outward[axis]) > .01:
        return
    up = np.eye(3)[axis]
    x = np.cross(up, -outward)
    rotation = np.column_stack([x, up, -outward])
    local = points @ rotation
    lo, hi = local[:, 1].min(), local[:, 1].max()
    for fraction in (.24, .76):
        y = lo + fraction * (hi - lo)
        strip = local[np.abs(local[:, 1] - y) <= TOOL["finger_span_m"] / 2]
        if len(strip) < 5:
            continue
        low, high = strip.min(axis=0), strip.max(axis=0)
        z = min(low[2] + .032, high[2] - .020, (low[2] + high[2]) / 2)
        pose = np.eye(4)
        pose[:3, :3] = rotation
        pose[:3, 3] = rotation @ [(low[0] + high[0]) / 2, y, z]
        yield pose


def sector_proposals(points, outward, accepted):
    """Fill each sector first, then sample both ends on elongated objects."""
    for pose in proposals(points, outward):
        if len(accepted) >= 2:
            break
        yield pose
    # A face may be unsupported when the object is on its side or suspended.
    # Preserve valid CAD grasps even when they need a different resting face.
    if not accepted and np.max(abs(outward)) >= .98:
        for pose in proposals(points, outward, reserve_support=False):
            if len(accepted) >= 2:
                break
            yield pose
    yield from body_offsets(points, outward)


def perturbations(sim, pose, offsets):
    """Count lifts with millimeter translations and degree rotations in the TCP frame."""
    count = 0
    for x, y, z, yaw in offsets:
        varied = pose.copy()
        varied[:3, 3] += pose[:3, :3] @ (np.array([x, y, z]) / 1000.)
        varied[:3, :3] = pose[:3, :3] @ Rotation.from_euler("z", yaw, degrees=True).as_matrix()
        count += sim.check(varied) is not None
    return count


def distinct(pose, accepted):
    """Reject near duplicates including a 180-degree exchange of the two fingers."""
    return all(abs(pose[:3, 0] @ other[:3, 0]) < .94 or
               np.linalg.norm(pose[:3, 3] - other[:3, 3]) >= .018 for other in accepted)


def generate(key, output):
    """Search each spherical direction independently and keep physically tested grasps."""
    mesh = model(key, Path("."))
    clearance = Clearance(mesh)
    seed = TargetPose(0, "object", "mesh", np.eye(4))
    check = ContactCheck(MESHES[key], CATALOG[key], TOOL, seed)
    points, _ = trimesh.sample.sample_surface(mesh, 4000, seed=42)
    points = np.concatenate([points, mesh.vertices])
    sim = LiftTest(key)
    rows, metrics = [], []
    rejects = Counter()
    probes = [(2, 0, 1, 2), (-2, 0, -1, -2), (0, 2, -1, 2), (0, -2, 1, -2)]
    for sector, outward in enumerate(directions()):
        accepted = []
        for pose in sector_proposals(points, outward, accepted):
            if not distinct(pose, accepted):
                continue
            row = dict(position_m=pose[:3, 3].tolist(),
                       quaternion_xyzw=Rotation.from_matrix(pose[:3, :3]).as_quat().tolist(),
                       opening_m=float(TOOL["max_gap_m"]), approach_m=APPROACH, source="axes", score=0.)
            if clearance.blocked(row):
                rejects["open"] += 1
                continue
            grasp = GraspCandidate(pose, "object", 0, 0., row["opening_m"], "preset", APPROACH)
            if not check.feasible(grasp):
                rejects["pads"] += 1
                continue
            error = sim.check(pose)
            if error is None:
                rejects["lift"] += 1
                continue
            passed = perturbations(sim, pose, probes)
            if passed < 2:
                rejects["perturbed"] += 1
                continue
            holdout = np.random.default_rng(20261224 + sector).uniform(-1., 1., (4, 4))
            verified = perturbations(sim, pose, holdout * [2., 2., 1., 2.])
            if verified < 2:
                rejects["validation"] += 1
                continue
            row["score"] = float(.1 * (passed + verified) + .20 * (1 - error / .015))
            rows.append(row)
            metrics.append(dict(object=key, sector=sector, outward_x=outward[0], outward_y=outward[1],
                                outward_z=outward[2], tilt_deg=float(np.rad2deg(np.arccos(outward[2]))),
                                lift_error_mm=1000*error, perturbed_pass=passed, validation_pass=verified))
            accepted.append(pose)
    for priority, i in enumerate(sorted(range(len(rows)), key=lambda i: -rows[i]["score"]), 1):
        rows[i]["priority"] = metrics[i]["priority"] = priority
    rows.sort(key=lambda r: r["priority"])
    metrics.sort(key=lambda r: r["priority"])
    data = dict(version=1, frame="object", object_id=key, gripper=TOOL_ID, grasps=rows)
    if rows:
        validate_library(data, key, TOOL)
        (output / (key + ".yaml")).write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    write_json(output / (key + ".json"), metrics)
    print(key, len(rows), len({r['sector'] for r in metrics}), dict(rejects), flush=True)


def write_checks(output, keys):
    """Keep per-grasp results and flag incomplete spheres before library activation."""
    checks, coverage, incomplete = [], [], []
    expected = set(range(len(directions())))
    for key in keys:
        rows = json.loads((output / (key + ".json")).read_text(encoding="utf-8"))
        checks.extend(rows)
        missing = sorted(expected.difference(row["sector"] for row in rows))
        upper = sum(row["outward_z"] > 1e-8 for row in rows)
        lower = sum(row["outward_z"] < -1e-8 for row in rows)
        coverage.append(dict(object=key, grasps=len(rows), directions=len(expected) - len(missing),
                             upper=upper, horizontal=len(rows) - upper - lower, lower=lower,
                             missing_sectors=" ".join(map(str, missing))))
        if missing or len(rows) < MIN_GRASPS:
            incomplete.append(key)
    write_rows(output / "checks.csv", checks)
    write_rows(output / "coverage.csv", coverage)
    if incomplete:
        raise SystemExit("Incomplete grasp coverage. Inspect coverage.csv for " + ", ".join(incomplete))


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
        for task in tasks:
            task.result()
    write_checks(args.output, keys)


if __name__ == "__main__":
    main()
