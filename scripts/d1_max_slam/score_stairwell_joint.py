"""Score actual PCT requests against matched-time ground-truth control queries."""

import hashlib
import json
import os
from pathlib import Path
import pickle

import numpy as np

from d1_max_slam.algorithms.pct_planner_original.backend import base_poses, load_planner, plan_xyz, select_layer
from d1_max_slam.global_planning import PlanRequest, checked_pose
from stairwell_planning import SCENE, check_path, collision_scene, endpoint_obstacles, report, save_search, trajectory


def only(rows, kind):
    """Reject missing and ambiguous events instead of selecting a convenient result."""
    events = [e for e in rows if e["event"] == kind]
    if len(events) != 1:
        raise ValueError(f"Expected a single {kind} event, got {len(events)}.")
    return events[0]


def verify_interruption(events):
    """Check the actual ROS withdrawals, held goal and fresh localization after recovery."""
    before = [r for r in events if r["case"] == "before_loss"]
    after = [r for r in events if r["case"] == "recovery"]
    loss = only(before, "relay")
    restore = only(after, "relay")
    gap = events[events.index(loss):events.index(restore)]
    previous = only([e for e in before if e.get("size")], "path")
    empty = only(gap, "path")
    wait = only(gap, "status")
    request = only(after, "request")
    published = only([e for e in after if e.get("size")], "path")
    if (loss["state"] != "lost" or restore["state"] != "tracking"
            or previous["published_s"] >= loss["time_s"]
            or any(e["event"] == "localization" and e["state"] != "tracking" for e in gap)
            or wait["state"] != "waiting_for_localization" or empty["size"] != 0
            or any(r["event"] in ("goal", "request") for r in gap)
            or any(r["event"] == "goal" for r in after)
            or only(before, "request")["goal"] != request["goal"]
            or not loss["time_s"] <= empty["published_s"] < restore["time_s"]
            or not restore["time_s"] <= request["pose_s"] <= request["time_s"] <= published["published_s"]):
        raise ValueError("The interruption did not clear and replan the original goal from a fresh pose.")
    return {"lost_s": loss["time_s"], "withdrawn_s": empty["published_s"],
            "tracking_s": restore["time_s"], "new_pose_s": request["pose_s"],
            "replanned_s": published["published_s"]}


def distance(a, b):
    """Return 3D position error in meters for two base poses."""
    return float(np.linalg.norm(np.subtract(a[:3], b[:3])))


def evaluate(root, name, request, model, origin, truth, published=None):
    """Replay native PCT, diagnosing layer rejection separately from a failed search.

    Args:
        root: Run directory containing the trusted paired maps.
        name: Unique basename of the trajectory being evaluated.
        request: Either the real request or its matched-time control.
        model: MuJoCo stairwell model with the D1 collision geometry.
        origin: Map origin expressed in scene coordinates, in meters.
        truth: Reference pose at request dispatch in map coordinates.
        published: ROS path event for a live run, or None for an offline control.
    """
    output = root / "analysis"
    planner, adapter = load_planner(Path(os.environ["D1_SLAM_WS"]) / "pct_planner/byangw",
                                    root / "map/map.pickle", root / "algorithm.yaml")
    start, goal = request.start, request.goal
    info = {"status": "no_path", "start": start, "goal": goal, "algorithm": "pct_planner_original",
            "endpoint_obstacles": {}}
    for key, pose in (("start", start), ("goal", goal)):
        info["endpoint_obstacles"][key] = endpoint_obstacles(model, origin, pose[:3], pose[3:])
        index = planner.pos2idx(np.array(pose[:2])).astype(int)
        layer = select_layer(planner, pose, index, adapter[f"{key}_layer"], adapter)
        info[f"{key}_layer"] = layer
        if layer is not None:
            y, x = index
            ground = float(planner.elev_g[layer, x, y])
            info[f"{key}_ground_z"] = ground
            reference = truth if key == "start" else goal
            info[f"{key}_ground_error_m"] = abs(ground + adapter["base_height"] - reference[2])
    xyz = plan_xyz(planner, adapter, request)
    if published is not None and (xyz is None) != (published["size"] == 0):
        raise ValueError(f"Native replay disagrees with the ROS result for {name}.")
    if xyz is None:
        info["reason"] = ("start_layer" if info["start_layer"] is None else
                          "goal_layer" if info["goal_layer"] is None else "search")
        return info
    path = base_poses(xyz)
    if published is not None:
        actual = np.loadtxt(root / "paths" / f"{name}.csv", delimiter=",", skiprows=1, ndmin=2)
        np.testing.assert_allclose(actual, path, rtol=0, atol=1e-8)
        if len(actual) != published["size"]:
            raise ValueError(f"Unexpected pose count for {name}.")
        path = actual
    cells = output / f"{name}_astar.csv"
    info.update(status="succeeded", poses=len(path),
                length_m=float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum()),
                start_error_m=distance(start, path[0]), goal_error_m=distance(goal, path[-1]),
                astar=save_search(planner, cells))
    # A* reports support heights. A robot at the nominal standing height is a
    # diagnostic comparison, not the body path published by the optimizer.
    discrete = np.loadtxt(cells, delimiter=",", skiprows=1, usecols=(1, 2, 3))
    discrete[:, 2] += model.key("standing").qpos[2]
    info["astar"]["nominal_body"] = check_path(
        model, origin, base_poses(discrete), output / f"{name}_nominal.csv")
    info.update(check_path(model, origin, path, output / f"{name}.csv"))
    return info


def score(root, schedule):
    """Validate captured requests and independently compare live and reference starts."""
    folder = root / "dog_floors"
    metrics = json.loads((folder / "metrics.json").read_text())
    # The paired map and replay start at rest. Preserve the recorded world
    # height when rescoring captures made with the older model.
    height = metrics.get("initial_base_height_m")
    if height is None:
        height = float(np.loadtxt(folder / "truth.tum", max_rows=1, usecols=3))
    map_height = metrics.get("map_base_height_m", height)
    model, origin = collision_scene(recorded_height=map_height)
    truth = trajectory(origin, height - map_height)
    poses = np.loadtxt(folder / "pose.tum")
    pose_ns = np.rint(poses[:, 0] * 1e9).astype(np.int64)
    with (root / "map/map.pickle").open("rb") as stream:
        data = pickle.load(stream)
    if (metrics["algorithm"] != "fast_lio_localization2"
            or metrics["map_sha256"] != hashlib.sha256((root / "map/map.pcd").read_bytes()).hexdigest()
            or metrics["map_sha256"] != data["source_pcd_sha256"]
            or metrics["scene_sha256"] != hashlib.sha256((SCENE / "scene.xml").read_bytes()).hexdigest()
            or metrics["route_sha256"] != hashlib.sha256((SCENE / "dog_floors.gt_200hz.tum").read_bytes()).hexdigest()):
        raise ValueError("Inconsistent localization, scene or planning inputs.")
    events = [json.loads(line) for line in (root / "events.jsonl").read_text().splitlines()]
    if [e["case"] for e in events if e["event"] == "goal"] != list(schedule):
        raise ValueError("Missing or unexpected benchmark goals.")
    recovery = verify_interruption(events)
    output = root / "analysis"
    output.mkdir(exist_ok=True)
    results = {}
    cases = [name for name in schedule if name != "before_loss"]
    for name in [*cases, "before_loss", "recovery"]:
        rows = [e for e in events if e["case"] == name]
        request = only(rows, "request")
        start, goal = checked_pose(request["start"]), checked_pose(request["goal"])
        timestamp = request["time_s"]
        pose_ns_used = round(request["pose_s"] * 1e9)
        reference = truth[round(timestamp * 1e9)]
        matches = poses[pose_ns == pose_ns_used, 1:]
        if (not any(np.allclose(start, pose, rtol=0, atol=1e-10) for pose in matches)
                or not 0 <= round(timestamp * 1e9) - pose_ns_used <= 1_000_000_000):
            raise ValueError(f"Unconfirmed localization snapshot for {name}.")
        if name != "recovery":
            instant, target = schedule[name]
            event = only(rows, "goal")
            if (event["goal"] != list(goal) or goal[:3] != tuple(target)
                    or not instant <= event["time_s"] <= instant + 0.1):
                raise ValueError(f"Unexpected goal for {name}.")
        terminal = only([e for e in rows if e.get("state") in ("no_path", "succeeded", "failed")], "status")
        # The later empty path at the injected loss belongs to the watchdog,
        # not the response to the original query. Its timing is checked above.
        until = recovery["lost_s"] if name == "before_loss" else float("inf")
        paths = [e for e in rows if e["event"] == "path" and timestamp <= e["published_s"] < until]
        if len(paths) < 2 or paths[0]["size"] or any(p["size"] for p in paths[1:-1]):
            raise ValueError(f"Incomplete planning response for {name}.")
        published = paths[-1]
        if bool(published["size"]) != (terminal["state"] == "succeeded"):
            raise ValueError(f"Path and status disagree for {name}.")
        if terminal["state"] == "failed":
            # A new adapter may now handle an old failure. Never substitute its
            # offline path for the recorded online response.
            replay = evaluate(root, name + "_replay", PlanRequest(start, goal), model, origin, reference)
            live = dict(start=start, goal=goal, status="failed", replay=replay)
        else:
            live = evaluate(root, name, PlanRequest(start, goal), model, origin, reference, published)
        control = evaluate(root, name + "_control", PlanRequest(checked_pose(reference), goal), model, origin, reference)
        live.update(control=control, request_s=timestamp, pose_s=request["pose_s"], result_s=published["published_s"],
                    pose_error_m=distance(start, truth[pose_ns_used]), dispatch_error_m=distance(start, reference))
        if published["size"]:
            first = np.loadtxt(root / "paths" / f"{name}.csv", delimiter=",", skiprows=1, max_rows=1)
            current = truth[round(published["published_s"] * 1e9)]
            live["first_gap_m"] = distance(first, current)
            if live["first_gap_m"] > 0:
                join = check_path(model, origin, np.stack([current, first]), output / f"{name}_join.csv")
                live["join_contacts"] = join["n_base_contacts"]
                live["join_whole_body_contacts"] = join["n_whole_body_contacts"]
        results[name] = live
        (output / f"{name}.json").write_text(json.dumps(live, indent=2, allow_nan=False) + "\n")
        print(name, live["status"], live.get("n_whole_body_contacts"),
              control["status"], control.get("n_whole_body_contacts"))
    groups = {"floor": [], "flight": [], "turn": [], "entrance": []}
    for name in cases:
        key = next((g for g in groups if name.startswith(g)), "flight")
        groups[key].append(name)
    groups["all"] = cases
    totals = {}
    for key, names in groups.items():
        live = [results[name] for name in names]
        controls = [r["control"] for r in live]
        totals[key] = {"cases": len(names), "returned": sum(r["status"] == "succeeded" for r in live),
                       "clear": sum(r.get("n_base_contacts") == 0 for r in live),
                       "control_clear": sum(r.get("n_base_contacts") == 0 for r in controls),
                       "whole_body_clear": sum(r.get("n_whole_body_contacts") == 0 for r in live),
                       "control_whole_body_clear": sum(r.get("n_whole_body_contacts") == 0 for r in controls)}
    summary = {"recovery": recovery, "totals": totals, "pcd_sha256": metrics["map_sha256"],
               "tomogram_sha256": hashlib.sha256((root / "map/map.pickle").read_bytes()).hexdigest(),
               "map_config": data["build_parameters"], "results": results}
    (output / "planning_checks.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    report(root, results, model, origin, joint=totals)
