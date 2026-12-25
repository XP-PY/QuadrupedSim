#!/usr/bin/env python3
"""Compare saved PCT and SCAN body curves on common portions of the stairwell."""

import argparse
from collections import Counter
import csv
from hashlib import sha256
import json
from pathlib import Path
import re

import numpy as np

from stairwell_geometry import (
    BACKTRACK, END_GAP, END_XY, END_Z, HEIGHT_BAND, MAX_RISER, MIN_PROGRESS,
    PROJECTION_JUMP, STEP, Polyline, Stairwell, global_checks, match_interval,
    project, projection_stats,
)
from stairwell_planning import SCENE, collision_scene


TRACE = ["s_m", "x", "y", "z", "support_rank", "ground_z_m", "height_error_m", "penetration_m",
         "clearance_m", "terrain_penetration_m", "obstacle_penetration_m", "qx", "qy", "qz", "qw"]
QUERIES = ("floor12 floor13 up12a turn12 up12b floor21 floor23 up23a turn23 up23b "
           "floor32 floor31 down32a turn32 down32b entrance21 down21a turn21 down21b").split()


def pct_timings(log):
    """Extract search and optimization times from live queries, ignoring offline reruns."""
    records = {}
    for block in log.split("Diagonal heuristic is used")[1:]:
        keys = re.findall(r"(?m)^(\w+) [\d.]+ succeeded$", block)
        searches = re.findall(r"path found, time elapsed: ([\d.]+) ms", block)
        opt = re.findall(r"Optimization finished .*?time elapsed: ([\d.]+) ms", block)
        if len(keys) == 1 and searches and len(opt) == 1:
            records[keys[0]] = dict(search_ms=sum(map(float, searches)), searches=len(searches),
                                    optimize_ms=float(opt[0]))
    return records


def scan_timings(log, cases):
    """Report native first-call timings only when output counts agree per query."""
    clean = re.sub(r"\x1b\[[0-9;]*m", "", log)
    blocks = re.split(r"Dispatching SCAN route at ([\d.]+)s on [^\n]*\n", clean)
    records = {}
    for key, case in cases.items():
        calls = []
        for stamp, block in zip(blocks[1::2], blocks[2::2], strict=True):
            if case["start_s"] <= float(stamp) < case["stop_s"]:
                calls.extend(re.findall(r"total time:([\d.eE+-]+),optimize:([\d.eE+-]+),refine:([\d.eE+-]+)", block))
        if calls and len(calls) == len(case["curves"]):
            total, opt, refine = (1000 * float(v) for v in calls[0])
            records[key] = dict(total_ms=total, init_optimize_ms=opt, refine_ms=refine)
    return records


def read_run(root, names):
    """Read a single replay, checking input identities and keeping missing outputs visible."""
    manifest = root / "captured.sha256"
    hashes = {}
    if manifest.exists():
        for line in manifest.read_text().splitlines():
            digest, sep, rel = line.partition("  ./")
            if sep:
                hashes[rel] = digest

    def read(rel):
        """Check captured bytes against the optional transfer manifest before parsing."""
        data = (root / rel).read_bytes()
        if rel in hashes and sha256(data).hexdigest() != hashes[rel]:
            raise ValueError(f"Capture checksum mismatch: {root / rel}")
        return data

    def log(rel):
        """Allow scoring when the collection command did not save native stdout."""
        return read(rel).decode(errors="replace") if (root / rel).is_file() else ""

    def path(rel, *, local=False):
        """Load recorded poses, dropping the offset column of timed previews."""
        lines = read(rel).decode().splitlines()
        header = ("offset_s," if local else "") + "x,y,z,qx,qy,qz,qw"
        if lines[0] != header:
            raise ValueError(f"Unexpected pose columns: {root / rel}")
        return Polyline(np.loadtxt(lines[1:], delimiter=",", ndmin=2)[:, int(local):])

    metrics = json.loads(read("dog_floors/metrics.json"))
    for key, file in [("scene", SCENE / "scene.xml"), ("route", SCENE / "dog_floors.gt_200hz.tum"),
                      ("map", root / "map/map.pcd")]:
        if sha256(file.read_bytes()).hexdigest() != metrics[key + "_sha256"]:
            raise ValueError(f"Replay has a different {key}: {root}")
    model, origin = collision_scene(recorded_height=metrics["map_base_height_m"])
    scene = Stairwell(model, origin)
    comparison = json.loads(read("comparison.json"))
    config = {row["name"]: {k: row[k] for k in ("algorithm", "horizon", "spacing", "replan")}
              for row in comparison["rows"] if row["name"] in names}
    checks = json.loads(read("analysis/planning_checks.json"))["results"]
    local = {}
    timing = {"pct": pct_timings(log("planner.log"))}
    configs = ["planning.yaml", "algorithm.yaml", "map/map.pickle"]
    for name in names:
        configs.extend(f"local_{name}/{file}.yaml" for file in ("algorithm", "experiment", "mount"))
        local[name] = json.loads(read(f"local_{name}/analysis/summary.json"))["results"]
        timing[name] = scan_timings(log(f"local_{name}/scan.log"), local[name])
    queries = []
    for key in QUERIES:
        request = checks[key]
        paths, extra = {}, {}
        if request["status"] == "succeeded":
            if not np.allclose(request["map_origin_world_m"], origin, atol=1e-7, rtol=0):
                raise ValueError(f"Map frame mismatch: {root.name}/{key}")
            paths["pct"] = path(f"paths/{key}.csv")
        for name in names:
            case = local[name][key]
            recorded = comparison["cases"][name][key]
            if case["curves"]:
                first = case["curves"][0]
                if not np.allclose(first["map_origin_world_m"], origin, atol=1e-7, rtol=0):
                    raise ValueError(f"Local frame mismatch: {root.name}/{name}/{key}")
                paths[name] = path(f"local_{name}/{first['file']}", local=True)
            extra[name] = dict(delay_s=recorded["delay_s"], blocked=recorded["blocked"],
                               active_hit=recorded["active_hit"] if recorded["sampled"] else None)
        for name in paths:
            extra.setdefault(name, {}).update(timing[name].get(key, {}))
        queries.append((key, local[names[0]][key]["group"], request, paths, extra))
    identity = {k: metrics[k] for k in ("algorithm", "scene_sha256", "route_sha256", "map_sha256")}
    identity["planning_sha256"] = {file: sha256(read(file)).hexdigest() for file in configs}
    return scene, dict(**identity, origin_m=origin.tolist(), standing_height_m=scene.height, trials=config), queries


def score_query(scene, run, names, step, key, group, request, paths, extra):
    """Keep complete previews and independent two- and three-way matched intervals."""
    projections = {}
    if "pct" in paths:
        for name in names:
            if name in paths:
                projections[name] = project(paths["pct"], paths[name], step)
                extra[name].update(projection_stats(projections[name]))
    case = dict(run=run, query=key, group=group, status=request["status"], windows={})
    cache = {}

    def window(label, members, bounds, issues):
        """Recompute each clipped curve without carrying over full-path extrema."""
        rows = {}
        for name in members:
            if name not in bounds:
                continue
            lo, hi = bounds[name]
            if (name, lo, hi) not in cache:
                cache[name, lo, hi] = scene.measure(paths[name], lo, hi, step)
            score, trace = cache[name, lo, hi]
            values = dict(start_m=lo, stop_m=hi, **score, geometric_pass=score["supported"] and not score["base_hit"])
            if label == "full":
                values.update(extra.get(name, {}))
                if name == "pct":
                    values.update(global_checks(key, request, paths[name], score))
            else:
                values["length_ratio"] = score["length_m"] / (bounds["pct"][1] - bounds["pct"][0])
                target = paths["pct"].at(bounds["pct"])
                offset = np.linalg.norm(trace[[0, -1], 1:4] - target, axis=1)
                values.update(start_offset_m=float(offset[0]), end_offset_m=float(offset[1]))
            rows[name] = dict(values=values, trace=trace)
        case["windows"][label] = dict(issues=issues, rows=rows)

    missing = [n + ":missing" for n in ("pct", *names) if n not in paths]
    window("full", ("pct", *names), {n: (0.0, p.length) for n, p in paths.items()}, missing)
    for label, selected in [("common", names), *[("pair_" + n, [n]) for n in names]]:
        members = ["pct", *selected]
        issues = [n + ":missing" for n in members if n not in paths]
        bounds = {}
        if not issues:
            bounds, issues = match_interval({name: projections[name] for name in selected})
        window(label, members, bounds, issues)
    return case


def aggregate(cases, label, members):
    """Summarize unweighted per-query scores and paired changes against PCT."""
    windows = [case["windows"][label] for case in cases]
    result = dict(queries=len(cases), complete=sum(len(w["rows"]) == len(members) for w in windows),
                  issues=Counter(issue for w in windows for issue in w["issues"]), planners={})
    for name in members:
        rows = [w["rows"][name]["values"] for w in windows if name in w["rows"]]
        stats = dict(outputs=len(rows), counts={}, medians={}, available={})
        for key in sorted({k for row in rows for k in row}):
            col = [r[key] for r in rows if r.get(key) is not None]
            if not col:
                continue
            stats["available"][key] = len(col)
            if isinstance(col[0], bool):
                stats["counts"][key] = sum(col)
            else:
                stats["medians"][key] = float(np.median(col))
        if label != "full" and name != "pct":
            reference = [w["rows"]["pct"]["values"] for w in windows if w["rows"]]
            stats["paired"] = {}
            for key in ("geometric_pass", "base_hit", "supported", "mean_curvature", "peak_curvature",
                        "length_m", "min_clearance_m", "mean_clearance_m", "height_mae_m", "max_slope_deg"):
                diff = np.array([r[key] - p[key] for r, p in zip(rows, reference, strict=True)
                                 if r[key] is not None and p[key] is not None])
                stats["paired"][key] = dict(lower=int((diff < -1e-8).sum()), higher=int((diff > 1e-8).sum()),
                                            tied=int((np.abs(diff) <= 1e-8).sum()),
                                            median_delta=float(np.median(diff)) if diff.size else None)
        result["planners"][name] = stats
    return result


def write_results(output, scene, names, settings, cases):
    """Write full precision tables and embed a compact trace copy for offline viewing."""
    members = {"full": ["pct", *names], "common": ["pct", *names], **{"pair_" + n: ["pct", n] for n in names}}
    summary = {label: aggregate(cases, label, group) for label, group in members.items()}
    runs = list(dict.fromkeys(c["run"] for c in cases))
    by_run = {run: {label: aggregate([c for c in cases if c["run"] == run], label, group)
                    for label, group in members.items()} for run in runs}
    by_group = {g: {label: aggregate([c for c in cases if c["group"] == g], label, group)
                    for label, group in members.items()} for g in sorted({c["group"] for c in cases})}
    result = dict(settings=settings, summary=summary, by_run=by_run, by_group=by_group)
    output.mkdir(parents=True, exist_ok=True)
    (output / "summary.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    keys = ["run", "query", "group", "status"]
    values = sorted({k for c in cases for w in c["windows"].values() for row in w["rows"].values()
                     for k in row["values"]})
    with (output / "queries.csv").open("w", newline="") as table, (output / "samples.csv").open("w", newline="") as traces:
        writer = csv.DictWriter(table, fieldnames=keys + ["window", "planner", "issues", "output", *values])
        writer.writeheader()
        raw = csv.writer(traces)
        raw.writerow(["run", "query", "window", "planner", *TRACE])
        for case in cases:
            for label, window in case["windows"].items():
                for name in members[label]:
                    row = window["rows"].get(name)
                    writer.writerow(dict(**{k: case[k] for k in keys}, window=label, planner=name,
                                         issues="|".join(window["issues"]), output=row is not None,
                                         **(row["values"] if row else {})))
                    if row:
                        trace = row["trace"]
                        prefix = [case["run"], case["query"], label, name]
                        raw.writerows(prefix + [x if np.isfinite(x) else "" for x in sample] for sample in trace)
                        row["trace"] = np.where(np.isfinite(trace), trace.round(5), None).tolist()
    boxes = []
    for i in [*range(412, 434), *range(510, 532)]:
        boxes.append([*(scene.center[i] - scene.origin), *scene.half[i], i in (433, 531)])
    template = Path(__file__).with_name("planning_quality.html").read_text()
    body = [*scene.model.geom_pos[scene.body], *scene.model.geom_size[scene.body]]
    data = json.dumps(dict(settings=settings, summary=summary, cases=cases, names=names, boxes=boxes, body=body),
                      allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    (output / "index.html").write_text(template.replace("__PLANNING_DATA__", data))
    for label, summary_row in summary.items():
        print(f"{label}: {summary_row['complete']}/{len(cases)} complete")
        for name, stats in summary_row["planners"].items():
            print(f"  {name}: {stats['outputs']} outputs, {stats['counts'].get('base_hit', 0)} overlaps, "
                  f"{stats['counts'].get('geometric_pass', 0)} geometry passes")
    print(f"Report: {output / 'index.html'}")


def main():
    """Evaluate two SCAN configurations sharing the same recorded global paths."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+", help="Stairwell SCAN tuning capture directories.")
    parser.add_argument("--trials", nargs=2, default=["h75", "s50"], help="Two local trial names in both captures.")
    parser.add_argument("--step", type=float, default=STEP, help="Maximum arc spacing in meters (0, 0.05].")
    parser.add_argument("--output", required=True, type=Path, help="Separate report directory.")
    args = parser.parse_args()
    if not 0 < args.step <= 0.05 or len(set(args.trials)) != 2 or "pct" in args.trials:
        parser.error("Use two different local trials and a step in (0, 0.05].")
    if len({root.name for root in args.runs}) != len(args.runs):
        parser.error("Each capture must have a unique name.")
    if any(args.output.resolve().is_relative_to(root.resolve()) for root in args.runs):
        parser.error("Write the report outside all input captures.")
    settings = dict(step_m=args.step, min_progress_m=MIN_PROGRESS, boundary_m=END_GAP, jump_m=PROJECTION_JUMP,
                    retreat_m=BACKTRACK, max_riser_m=MAX_RISER, height_band_m=HEIGHT_BAND,
                    end_xy_m=END_XY, end_z_m=END_Z)
    cases = []
    for root in args.runs:
        scene, identity, queries = read_run(root, args.trials)
        if settings.setdefault("inputs", identity) != identity:
            raise ValueError(f"Cannot pool different scenes, maps, origins or trials: {root}")
        cases.extend(score_query(scene, root.name, args.trials, args.step, *q) for q in queries)
    write_results(args.output, scene, args.trials, settings, cases)


if __name__ == "__main__":
    main()
