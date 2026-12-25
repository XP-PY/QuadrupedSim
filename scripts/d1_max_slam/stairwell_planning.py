#!/usr/bin/env python3
"""Run fixed stairwell queries and check the published base poses against MuJoCo."""

import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / "sim/scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell"
CONFIG = ROOT / "src/d1_max_slam/config"
A, B, C = ([17.0, 0.0, z] for z in (0.0377, 3.5377, 7.0377))
U, V = [20.0, -1.15, A[2]], [20.0, 1.15, B[2]]
QUERIES = {
    "corridor": ([5.0, 0.0, A[2]], A), "flat": ([12.0, 0.0, A[2]], A),
    "up12": (A, B), "up23": (B, C), "up13": (A, C),
    "down31": (C, A), "down32": (C, B), "down21": (B, A),
    "entrance12": (U, V), "entrance21": (V, U),
}


def queries(approach):
    """Keep historical wall-adjacent endpoints and optionally test two clear approaches."""
    if not approach:
        return QUERIES
    lower, upper = [21.3, -1.15, A[2]], [21.3, 1.15, B[2]]
    return dict(QUERIES, approach12=(lower, upper), approach21=(upper, lower))


def query(root, algorithm, parameters, approach):
    """Collect each ROS query in a fresh directory, retaining explicit no-path results."""
    profile = yaml.safe_load((CONFIG / "experiments/pct_planner_building.yaml").read_text())
    profile["algorithm"] = algorithm
    profile["map"]["path"] = "../../map/map.pickle"
    benchmark = Path(__file__).with_name("benchmark_global_planning.py")
    override = ["--algorithm-config", parameters] if parameters else []
    (root / "planning").mkdir()
    with tempfile.TemporaryDirectory() as temp:
        for name, (start, goal) in queries(approach).items():
            folder = root / "planning" / name
            profile["start"]["position"], profile["goal"]["position"] = start, goal
            config = Path(temp) / f"{name}.yaml"
            config.write_text(yaml.safe_dump(profile, sort_keys=False))
            result = subprocess.run([sys.executable, benchmark, config, "--map-path",
                                     root / "map/map.pickle", "--output-dir", folder, *override])
            if result.returncode and json.loads((folder / "metrics.json").read_text())["status"] != "no_path":
                result.check_returncode()


def collision_scene(map_stance="standing", *, recorded_height=None):
    """Load the articulated collision model and recover the map origin in world coordinates.

    Args:
        map_stance: Keyframe used to acquire a fixed-query map. Historical maps used home.
        recorded_height: Initial world base height in meters from a paired replay, if available.
    """
    robot = mujoco.MjSpec.from_file(str(ROOT / "sim/robots/d1_max/robot.xml"))
    # Keep the original joints, collision defaults and exclusions without loading CAD meshes.
    for geom in list(robot.geoms):
        if geom.meshname and not (geom.conaffinity or geom.contype):
            robot.delete(geom)
    used = {geom.meshname for geom in robot.geoms}
    for mesh in list(robot.meshes):
        if mesh.name not in used:
            robot.delete(mesh)
    scene = mujoco.MjSpec.from_file(str(SCENE / "scene.xml"))
    robot.attach(scene, prefix="", frame=robot.worldbody.add_frame())
    model = robot.compile()
    if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "standing") < 0:
        raise ValueError("Missing standing keyframe. Run python scripts/d1_max/build_d1_model.py.")
    first = np.loadtxt(SCENE / "dog_floors.gt_200hz.tum", max_rows=1, skiprows=1)
    if not np.allclose(first[4:], [0, 0, 0, 1]):
        raise ValueError("The fixed queries require an axis-aligned initial pose.")
    height = model.key(map_stance).qpos[2] if recorded_height is None else recorded_height
    mount = yaml.safe_load((CONFIG / "calibration/d1_max_lidar.yaml").read_text())
    origin = np.array([first[1], first[2], height]) + np.array(mount["transforms"]["rslidar_head"])[:3, 3]
    return model, origin


def trajectory(origin, height_offset=0.0):
    """Convert the 200 Hz reference to the nominal starting sensor frame without fitting."""
    source = np.loadtxt(SCENE / "dog_floors.gt_200hz.tum")
    ticks = np.rint((source[:, 0] - source[0, 0]) * 1e9).astype(np.int64)
    if not np.array_equal(ticks, np.arange(len(ticks)) * 5_000_000):
        raise ValueError("Expected the official 200 Hz reference.")
    poses = source[:, 1:].copy()
    poses[:, :2] -= origin[:2]
    poses[:, 2] += 0.0377 + height_offset - poses[0, 2]
    return {t: pose for t, pose in zip(ticks, poses, strict=True)}


def standing_data(model):
    """Start each geometric check with all sixteen joints at the shared stance."""
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("standing").id)
    return data


def overlaps(model, data, position, orientation):
    """Return maximum penetration per robot link and static obstacle at an XYZW pose."""
    data.qpos[:3] = position
    data.qpos[3:7] = np.asarray(orientation)[[3, 0, 1, 2]]
    mujoco.mj_fwdPosition(model, data)
    hits = {}
    for contact in data.contact:
        # Zero-depth tire support and numerical noise do not count as overlaps.
        if contact.dist >= -1e-5:
            continue
        first, second = map(int, contact.geom)
        if model.geom_bodyid[first] == 0:
            first, second = second, first
        if model.geom_bodyid[first] == 0 or model.geom_bodyid[second] != 0:
            continue
        pair = (model.geom(first).name, model.geom(second).name)
        hits[pair] = max(hits.get(pair, 0.0), -float(contact.dist))
    return hits


def endpoint_obstacles(model, origin, point, orientation):
    """Check the entire standing robot at the requested pose independently of path availability."""
    hits = overlaps(model, standing_data(model), origin + point, orientation)
    return sorted({obstacle for _, obstacle in hits})


def check_path(model, origin, path, output):
    """Interpolate along 3D arc length and record penetrations at intervals up to 5 cm."""
    distances = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path[:, :3], axis=0), axis=1))]
    keep = np.r_[np.diff(distances) > 0, True]
    if keep.sum() < 2 or not np.isfinite(path).all():
        raise ValueError("Expected a finite path with nonzero length.")
    samples = np.linspace(0, distances[-1], int(np.ceil(distances[-1] / 0.05)) + 1)
    xyz = np.column_stack([np.interp(samples, distances[keep], col[keep]) for col in path[:, :3].T])
    quat = Slerp(distances[keep], Rotation.from_quat(path[keep, 3:]))(samples).as_quat()
    data = standing_data(model)
    obstacles, links, support = set(), set(), []
    depths = {"base": [], "leg": [], "wheel": [], "whole_body": []}
    downward = np.array([0.0, 0.0, -1.0])
    # Scene surfaces are group 0. A ray must never hit any part of the robot.
    terrain = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    with output.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["s_m", "map_x", "map_y", "map_z", "box_overlap_m", "obstacles", "ground_distance_m",
                         "leg_overlap_m", "wheel_overlap_m", "whole_body_overlap_m", "contact_pairs"])
        for s, p, q in zip(samples, xyz, quat, strict=True):
            hits = overlaps(model, data, p + origin, q)
            peak = {"base": 0.0, "leg": 0.0, "wheel": 0.0}
            for (link, obstacle), depth in hits.items():
                part = ("base" if link == "BASE_LINK_collision" else
                        "wheel" if link.endswith("_FOOT_LINK_collision") else "leg")
                peak[part] = max(peak[part], depth)
                obstacles.add(obstacle)
                links.add(link)
            peak["whole_body"] = max(peak.values())
            for part, value in peak.items():
                depths[part].append(value)
            distance = mujoco.mj_ray(model, data, data.qpos[:3], downward, terrain, True, -1, None)
            if distance >= 0:
                support.append(distance)
            names = " ".join(sorted({obstacle for _, obstacle in hits}))
            pairs = " ".join(f"{link}/{obstacle}" for link, obstacle in sorted(hits))
            writer.writerow([s, *p, peak["base"], names, distance, peak["leg"], peak["wheel"],
                             peak["whole_body"], pairs])
    return {
        "stance": "standing", "map_origin_world_m": origin.tolist(),
        "missing_support": len(samples) - len(support),
        "min_clearance_m": min(support, default=None), "max_clearance_m": max(support, default=None),
        "samples": len(samples), "max_overlap_m": max(depths["base"]),
        **{f"n_{part}_contacts": int(np.count_nonzero(values)) for part, values in depths.items()},
        "max_whole_body_overlap_m": max(depths["whole_body"]),
        "obstacles": sorted(obstacles), "contact_geoms": sorted(links),
        "max_x_map_m": float(path[:, 0].max()),
    }


def inspect_astar(folder, tomogram, profile, path, output):
    """Replay a trusted tomogram and export discrete search cells only for a matching result."""
    from d1_max_slam.global_planning import PlanRequest, planning_config

    if profile["algorithm"] == "pct_planner_original":
        from d1_max_slam.algorithms.pct_planner_original.backend import load_planner, plan_xyz
        source = "byangw"
    elif profile["algorithm"] == "pct_planner":
        from d1_max_slam.algorithms.pct_planner.backend import load_planner, plan_xyz
        source = "limx"
    else:
        raise ValueError("Only PCT backends support native search inspection.")
    config = planning_config(profile, folder / "experiment.yaml", str(tomogram))
    planner, navigation = load_planner(Path(os.environ["D1_SLAM_WS"]) / "pct_planner" / source,
                                       tomogram, folder / "algorithm.yaml")
    replay = plan_xyz(planner, navigation, PlanRequest(config.start, config.goal))
    if path is None:
        if replay is not None:
            raise ValueError(f"Replay unexpectedly returned a path for {folder.name}.")
        costs = []
        for pose in (config.start, config.goal):
            y, x = map(int, planner.pos2idx(np.asarray(pose[:2])))
            costs.append(float(planner.trav[:, x, y].min()))
        return {"min_endpoint_costs": costs, "cost_threshold": planner.astar_cost_threshold}
    if replay is None or replay.shape != path[:, :3].shape:
        raise ValueError(f"Replay disagrees with the published path for {folder.name}.")
    np.testing.assert_allclose(replay, path[:, :3], atol=1e-8, rtol=0)
    return save_search(planner, output)


def save_search(planner, output):
    """Export the exact native A* cells after verifying a successful query."""
    # The native result omits the start and reports layer, X, Y, unlike start_idx.
    raw = planner.planner.get_path_finder().get_result_matrix().astype(int)
    cells = np.vstack((planner.start_idx[[0, 2, 1]], raw))
    layer, x, y = cells.T
    xy = (cells[:, 1:] - planner.offset) * planner.resolution + planner.center
    ground = planner.elev_g[layer, x, y].astype(float)
    cost = planner.trav[layer, x, y]
    np.savetxt(output, np.column_stack((layer, xy, ground, cost)), delimiter=",",
               header="layer,map_x,map_y,ground_z,cost", comments="")
    return {"max_ground_step_m": float(np.max(np.abs(np.diff(ground)))),
            "max_x_map_m": float(xy[:, 0].max())}


def report(root, results, model, origin, *, joint=False):
    """Embed sampled paths and the scene's slab and stair profiles for offline viewing."""
    # The two flights overlap in side view. Contact labels always come from 3D geometry.
    profiles = []
    for index in [0, 434, 532, *range(412, 433), *range(510, 531)]:
        geom = model.geom(f"stairwell_{index:04d}")
        center = geom.pos - origin
        profiles.append(np.r_[center - geom.size, center + geom.size].round(4).tolist())
    traces = {}
    for name, info in results.items():
        for key, entry in [(name, info), (name + "_control", info.get("control"))]:
            if not entry or entry["status"] != "succeeded":
                continue
            with (root / "analysis" / f"{key}.csv").open() as stream:
                samples = [[*(round(float(row[k]), 6) for k in ("s_m", "map_x", "map_y", "map_z",
                                                                  "whole_body_overlap_m")),
                            row["contact_pairs"], float(row["box_overlap_m"])] for row in csv.DictReader(stream)]
            traces[key] = {"base": samples}
            if "astar" in entry:
                cells = np.loadtxt(root / "analysis" / f"{key}_astar.csv", skiprows=1, delimiter=",")
                traces[key]["ground"] = cells[:, :4].round(5).tolist()
    payload = json.dumps({"profiles": profiles, "results": results, "traces": traces, "joint": joint,
                          "mapHeight": origin[2] + A[2], "standingHeight": model.key("standing").qpos[2]},
                         allow_nan=False)
    template = Path(__file__).with_suffix(".html").read_text()
    (root / "index.html").write_text(template.replace("__PLANNING_DATA__", payload.replace("<", "\\u003c")))


def score(root, trace, map_stance=None):
    """Check map identity and endpoints, keeping missing paths distinct from collision-free ones."""
    if map_stance is None:
        source = root / "map_input.json"
        map_stance = json.loads(source.read_text()).get("stance", "home") if source.exists() else "standing"
    if map_stance not in ("standing", "home"):
        raise ValueError("Expected a standing or home map acquisition pose.")
    model, origin = collision_scene(map_stance)
    tomogram = root / "map/map.pickle"
    digest = hashlib.sha256(tomogram.read_bytes()).hexdigest()
    out = root / "analysis"
    out.mkdir(exist_ok=True)
    results = {}
    approach = any((root / "planning" / k).exists() for k in ("approach12", "approach21"))
    for name, (start, goal) in queries(approach).items():
        folder = root / "planning" / name
        info = json.loads((folder / "metrics.json").read_text())
        profile = yaml.safe_load((folder / "experiment.yaml").read_text())
        if (info["map_sha256"] != digest or info["frame"] != "map" or info["algorithm"] != profile["algorithm"] or
                profile["start"]["position"] != start or profile["goal"]["position"] != goal):
            raise ValueError(f"Unexpected planning inputs for {name}.")
        info["endpoint_obstacles"] = {
            key: endpoint_obstacles(model, origin, profile[key]["position"], profile[key]["orientation"])
            for key in ("start", "goal")
        }
        path = None
        if info["status"] == "succeeded":
            path = np.loadtxt(folder / "path.csv", delimiter=",", skiprows=1, ndmin=2)
            if path.shape != (info["poses"], 7):
                raise ValueError(f"Incomplete path for {name}.")
            info.update(check_path(model, origin, path, out / f"{name}.csv"))
        elif info["status"] != "no_path" or (folder / "path.csv").exists():
            raise ValueError(f"Invalid query result for {name}.")
        if trace:
            info["astar"] = inspect_astar(folder, tomogram, profile, path, out / f"{name}_astar.csv")
        results[name] = dict(info, start=start, goal=goal)
        print(name, info["status"], info.get("n_whole_body_contacts"), info.get("samples"))
    (out / "planning_checks.json").write_text(json.dumps(results, indent=2, allow_nan=False) + "\n")
    report(root, results, model, origin)


def main():
    """Run ROS queries or rescore saved paths without controlling the robot."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="Directory containing map/map.pickle.")
    parser.add_argument("--algorithm", choices=("pct_planner", "pct_planner_original"), default="pct_planner")
    parser.add_argument("--algorithm-config", type=Path, help="Override the selected planner YAML for new queries.")
    parser.add_argument("--map-stance", choices=("standing", "home"),
                        help="Override map_input.json. Use home for legacy maps without metadata.")
    parser.add_argument("--approach", action="store_true", help="Also query the clear stair approaches.")
    parser.add_argument("--query", action="store_true", help="Run the ten ROS queries before scoring.")
    parser.add_argument("--inspect-astar", action="store_true",
                        help="Replay a trusted local pickle with native PCT and record search cells.")
    args = parser.parse_args()
    root = args.root.resolve()
    if args.query:
        query(root, args.algorithm, args.algorithm_config, args.approach)
    score(root, args.inspect_astar, args.map_stance)


if __name__ == "__main__":
    main()
