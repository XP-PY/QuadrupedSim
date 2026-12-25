#!/usr/bin/env python3
"""Screen upstream PCT parameters on a fixed D1 stairwell point cloud without ROS launch."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
import csv
import json
import multiprocessing
import os
from pathlib import Path
import pickle
import random
import tempfile

import numpy as np
import yaml

from build_pct_original import DEFAULT, build, load_points
from d1_max_slam.algorithms.pct_planner_original.backend import base_poses, load_planner, plan_xyz
from d1_max_slam.global_planning import PlanRequest
from stairwell_planning import QUERIES, check_path, collision_scene, queries

PLANNER = DEFAULT.with_name("pct_planner_original.yaml")


def variants():
    """Yield the Building profile, a controlled step/inflation grid and a seeded wider search."""
    default = yaml.safe_load(DEFAULT.read_text())
    yield default
    for step in (0.20, 0.24, 0.28, 0.32):
        for margin, radius in ((0.1, 0.0), (0.1, 0.1), (0.2, 0.1), (0.4, 0.2)):
            config = deepcopy(default)
            config["trav"].update(step_max=step, safe_margin=margin, inflation=radius)
            yield config
    rng = random.Random(43)
    for _ in range(80):
        config = deepcopy(default)
        config["map"].update(resolution=rng.choice([0.10, 0.12, 0.15, 0.18, 0.20]),
                             slice_dh=rng.choice([0.3, 0.4, 0.5, 0.6, 0.75]),
                             ground_h=rng.choice([-1.0, -0.6, -0.5, 0.0]))
        config["trav"].update(kernel_size=rng.choice([5, 7, 9]), step_max=rng.choice([0.22, 0.25, 0.3]),
                              slope_max=rng.choice([0.4, 0.65, 0.85, 1.0]),
                              standable_ratio=rng.choice([0.05, 0.1, 0.2]),
                              safe_margin=rng.choice([0.05, 0.1, 0.2, 0.3]),
                              inflation=rng.choice([0.0, 0.1, 0.15, 0.2]))
        yield config


def profiles(stage):
    """Recreate the map sweep, two-seed optimizer comparison or single-parameter reversions."""
    planner = yaml.safe_load(PLANNER.read_text())
    if stage == "sweep":
        return [dict(name=f"map{i:03d}", settings=s, planner=planner) for i, s in enumerate(variants())]
    trials = []
    if stage == "optimizers":
        maps = list(variants())
        # Six profiles cleared the six same-XY crossings in the first sweep.
        for i in (56, 57, 76, 78, 84, 96):
            for name, rate in (("q10", 10.0), ("q3", 3.0), ("q1", 1.0), ("cubic", 10.0)):
                params = deepcopy(planner)
                params["planner"].update(use_quintic=name != "cubic", max_heading_rate=rate)
                trials.append(dict(name=f"map{i:03d}_{name}", settings=maps[i], planner=params))
    else:
        selected = yaml.safe_load(DEFAULT.with_name("pct_original_map_stairwell.yaml").read_text())
        trials.append(dict(name="selected", settings=selected, planner=planner))
        for section, values in yaml.safe_load(DEFAULT.read_text()).items():
            for key, value in values.items():
                if value != selected[section][key]:
                    config = deepcopy(selected)
                    config[section][key] = value
                    trials.append(dict(name=f"reset_{key}", settings=config, planner=planner))
    return trials


def evaluate(folder, name, settings, planner_settings, approach, map_stance):
    """Score independent native calls with the same D1 footprint as the ROS runs."""
    model, origin = collision_scene(map_stance)
    results = {}
    source = Path(os.environ["D1_SLAM_WS"]) / "pct_planner/byangw"
    for key, (start, goal) in queries(approach).items():
        planner, adapter = load_planner(source, folder / "map.pickle", folder / "planner.yaml")
        xyz = plan_xyz(planner, adapter, PlanRequest(tuple(start), tuple(goal)))
        if xyz is None:
            results[key] = {"status": "no_path"}
        else:
            checks = check_path(model, origin, base_poses(xyz), folder / "samples.csv")
            cells = planner.planner.get_path_finder().get_result_matrix().astype(int)
            cells = np.vstack((planner.start_idx[[0, 2, 1]], cells))
            ground = planner.elev_g[tuple(cells.T)]
            results[key] = dict(checks, status="succeeded",
                                max_ground_step_m=float(np.abs(np.diff(ground)).max()),
                                goal_error_m=float(np.linalg.norm(xyz[-1] - goal)),
                                start_error_m=float(np.linalg.norm(xyz[0] - start)))
        del planner
    return dict(name=name, settings=settings, planner=planner_settings, results=results)


def compact(trial):
    """Separate clear crossings from paths with contacts and count flat controls independently."""
    results = trial["results"]
    cross = [v for k, v in results.items() if k in QUERIES and QUERIES[k][0][2] != QUERIES[k][1][2]]
    routes = [v for v in cross if v["status"] == "succeeded"]
    clear = [v for v in routes if v["n_base_contacts"] == 0]
    return dict(name=trial["name"], returned=len(routes), clear=len(clear),
                whole_body_clear=sum(v["n_whole_body_contacts"] == 0 for v in routes),
                whole_body_contacts=sum(v["n_whole_body_contacts"] for v in routes),
                approach=sum(results[k].get("n_base_contacts") == 0 for k in results if k.startswith("approach")),
                flat=sum(results[k].get("n_base_contacts") == 0 for k in ("flat", "corridor")),
                jump=sum(v["max_ground_step_m"] > 0.3 for v in routes),
                contacts=sum(v["n_base_contacts"] for v in routes),
                worst_goal=max((v["goal_error_m"] for v in routes), default=None))


def main():
    """Build each map on the GPU, then screen candidates in separate CPU processes."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pcd", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=3)
    parser.add_argument("--map-stance", choices=("standing", "home"), default="standing",
                        help="Map acquisition pose. Use home for maps from before the shared standing pose.")
    parser.add_argument("--approach", action="store_true", help="Include the two clear stair approaches.")
    parser.add_argument("--stage", choices=("sweep", "optimizers", "reset"), default="sweep")
    args = parser.parse_args()
    points = load_points(args.pcd)
    trials = profiles(args.stage)
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / "profiles.json").write_text(json.dumps(trials, indent=2) + "\n")
    with (args.output / "trials.jsonl").open("w") as log, (args.output / "summary.csv").open("w") as csvfile:
        writer = None
        with ProcessPoolExecutor(args.workers, mp_context=multiprocessing.get_context("spawn")) as pool:
            for offset in range(0, len(trials), args.workers):
                with tempfile.TemporaryDirectory() as tmp:
                    pending = []
                    for i, trial in enumerate(trials[offset:offset + args.workers]):
                        folder = Path(tmp) / str(i)
                        folder.mkdir()
                        data = build(points, trial["settings"])
                        with (folder / "map.pickle").open("wb") as stream:
                            pickle.dump(data, stream, protocol=pickle.HIGHEST_PROTOCOL)
                        (folder / "planner.yaml").write_text(yaml.safe_dump(trial["planner"]))
                        pending.append(pool.submit(evaluate, folder, trial["name"], trial["settings"],
                                                   trial["planner"], args.approach, args.map_stance))
                    for future in pending:
                        result = future.result()
                        print(json.dumps(result, allow_nan=False), file=log, flush=True)
                        row = compact(result)
                        if writer is None:
                            writer = csv.DictWriter(csvfile, fieldnames=row.keys())
                            writer.writeheader()
                        writer.writerow(row)
                        csvfile.flush()
                        print(row, flush=True)


if __name__ == "__main__":
    main()
