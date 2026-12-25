#!/usr/bin/env python3
"""Score recorded SCAN previews in the same MuJoCo scene as their live PCT routes."""

import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import re
from statistics import median

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from stairwell_planning import check_path, collision_scene, overlaps, standing_data, trajectory


def read_events(path):
    """Read a complete journal in observer callback order."""
    return [json.loads(line) for line in path.read_text().splitlines()]


def community_dispatches(log):
    """Match dispatch and native acceptance by namespace using wall-clock log timestamps."""
    records = {}
    for line in log.splitlines():
        sent = re.search(r"\[([\d.]+)\] .*Dispatching SCAN route at ([\d.]+)s on "
                         r"/d1_max_slam/(scan_\w+)/initial_path with (\d+)/(\d+) waypoints", line)
        if sent:
            records[sent[3]] = dict(sent_wall_s=float(sent[1]), body_s=float(sent[2]), points=int(sent[4]),
                                    original=int(sent[5]), acceptance_wall_s=None, mismatch=False)
            continue
        native = re.search(r"\[([\d.]+)\] .*\.(scan_\w+)\.scan_planner_node\]: (.*)", line)
        if native and native[2] in records:
            record = records[native[2]]
            if "Reference path accepted" in native[3]:
                record["acceptance_wall_s"] = round(float(native[1]) - record["sent_wall_s"], 6)
            if "Local target progress mismatch" in native[3]:
                record["mismatch"] = True
    return list(records.values())


def tron2_diagnostics(log):
    """Extract per-worker evidence from the pinned native node's throttled log.

    Logged progress refers to horizontal reference arc length. It is absent
    when target selection fails and must not be inferred from a later curve.
    """
    workers = {}
    for line in log.splitlines():
        dispatch = re.search(r"Dispatching SCAN route at ([\d.]+)s on /d1_max_slam/(scan_\w+)/", line)
        if dispatch:
            workers[dispatch[2]] = dict(body_s=float(dispatch[1]), progress=[], rejected=False,
                                        no_target=False, collision_veto=False, astar_retry=False)
            continue
        node = re.search(r"\.(scan_\w+)\.scan_planner_node\]", line)
        if not node or node[1] not in workers:
            continue
        item = workers[node[1]]
        item["rejected"] |= "Reject reference path:" in line
        item["no_target"] |= "no safe replacement was found" in line
        item["collision_veto"] |= "Collision check failed before publish" in line
        item["astar_retry"] |= "Retry with dense full A* seed" in line
        start = re.search(r"(?:first point is |Reference start error: xy=)([\d.]+)m", line)
        if start:
            item["start_xy_m"] = float(start[1])
        shift = re.search(r"apply uniform Z alignment ([+-]?[\d.]+)m", line)
        if shift:
            item["z_shift_m"] = float(shift[1])
        step = re.search(r"progress=([\d.]+)/([\d.]+)m error=([\d.]+)m target=([\d.]+)m", line)
        if step:
            item["progress"].append(dict(arc_m=float(step[1]), total_m=float(step[2]),
                                         error_m=float(step[3]), target_m=float(step[4])))
    return list(workers.values())


def dispatch_projection(reference, body):
    """Reconstruct the initial TRON2 XY projection at dispatch for offline analysis.

    Use only the original PCT route and the measured base. The planner may
    receive newer odometry before computing its first target. Height is
    relative to the first waypoint because the native Z offset is uniform.
    """
    points = []
    for pose in reference:
        if not points or np.linalg.norm(pose[:2] - points[-1][:2]) >= 1e-3:
            points.append(pose)
    if len(points) < 2:
        return None
    distance, progress, height, arc = float("inf"), 0.0, 0.0, 0.0
    for start, end in zip(points, points[1:]):
        delta = end[:2] - start[:2]
        length = np.linalg.norm(delta)
        ratio = np.clip((body[:2] - start[:2]) @ delta / (delta @ delta), 0.0, 1.0)
        gap = np.linalg.norm(body[:2] - (start[:2] + ratio * delta))
        candidate = arc + ratio * length
        if gap < distance - 1e-6 or (abs(gap - distance) <= 1e-6 and candidate > progress):
            distance, progress = gap, candidate
            height = start[2] + ratio * (end[2] - start[2]) - points[0][2]
        arc += length
    return dict(arc_m=float(progress), total_m=float(arc), xy_error_m=float(distance), dz_m=float(height))


def match_windows(global_events, local_events, end):
    """Pair each preview with the PCT path valid at the native trajectory start.

    Use the published stamp of the next withdrawal or replacement as the
    exclusive upper bound. Keep a preview immediately withdrawn at the same
    clock tick as a zero-duration preview of the ending route. A preview
    published and received at the last replay tick also has no active samples.
    """
    paths = [e for e in global_events if e["event"] == "path"]
    outputs = [e for e in local_events if e["event"] == "trajectory"]
    previews = []
    for i, event in enumerate(outputs):
        if not event["size"]:
            continue
        following = outputs[i + 1] if i + 1 < len(outputs) else None
        preview = dict(event, replaced_s=following["time_s"] if following else end)
        if (following and not following["size"]
                and event["start_s"] == event["time_s"] == following["time_s"] == following["start_s"]):
            preview["withdrawn_at_start"] = True
        previews.append(preview)
    keys = Counter((e["start_s"], e["size"]) for e in previews)
    if keys != Counter((e["start_s"], e["size"]) for e in local_events if e["event"] == "path" and e["size"]):
        raise ValueError("Local preview paths and timed trajectories disagree.")
    windows = {}
    for i, path in enumerate(paths):
        if not path["size"]:
            continue
        key = path["case"]
        start = path["published_s"]
        stop = paths[i + 1]["published_s"] if i + 1 < len(paths) else end
        if key in windows or stop <= start:
            raise ValueError(f"Ambiguous or empty PCT interval for {key}.")
        states = [e["state"] for e in local_events if e["event"] == "status" and start <= e["time_s"] < stop]
        curves = [dict(e, replaced_s=min(stop, e["replaced_s"])) for e in previews if start <= e["start_s"] < stop]
        if i + 1 < len(paths) and not paths[i + 1]["size"]:
            curves.extend(e for e in previews if e["start_s"] == stop and e.get("withdrawn_at_start"))
        elif i + 1 == len(paths):
            # The final path is still valid when the replay clock stops.
            curves.extend(dict(e, replaced_s=end, at_replay_end=True) for e in previews
                          if e["start_s"] == e["time_s"] == end)
        windows[key] = dict(start_s=start, stop_s=stop, states=states, curves=curves, size=path["size"])
    if sum(len(w["curves"]) for w in windows.values()) != len(previews):
        raise ValueError("Unmatched SCAN trajectory outside the valid PCT intervals.")
    return windows


def projected_advance(reference, endpoints):
    """Measure signed progress between two points along their nearest 3D PCT segments."""
    segments = np.diff(reference, axis=0)
    length = np.linalg.norm(segments, axis=1)
    start = np.r_[0, np.cumsum(length[:-1])]
    if not np.any(length):
        raise ValueError("Expected a nonzero PCT reference for the local preview.")
    direction = segments / np.where(length > 0, length, 1)[:, None]
    arc = []
    for point in endpoints:
        delta = point - reference[:-1]
        offset = np.clip((delta * direction).sum(axis=1), 0, length)
        index = np.linalg.norm(delta - direction * offset[:, None], axis=1).argmin()
        arc.append(start[index] + offset[index])
    return float(arc[1] - arc[0])


def path_deviation(reference, samples):
    """Measure peak distance from 3D preview samples to the original PCT polyline."""
    segments = np.diff(reference, axis=0)
    squared = np.sum(segments ** 2, axis=1)
    delta = np.asarray(samples, dtype=float)[:, None, :] - reference[None, :-1, :]
    fractions = np.sum(delta * segments, axis=2) / np.where(squared > 0, squared, 1.0)
    delta -= np.clip(fractions, 0.0, 1.0)[:, :, None] * segments
    return float(np.sqrt(np.max(np.min(np.sum(delta ** 2, axis=2), axis=1))))


def start_contacts(model, origin, scan, localized, truth):
    """Isolate position, attitude, pitch and yaw effects at the first preview sample."""
    data = standing_data(model)

    def peak(xyz, quat):
        """Return the largest penetration of the base box in meters."""
        contacts = overlaps(model, data, origin + xyz, quat)
        return max((v for (link, _), v in contacts.items() if link == "BASE_LINK_collision"), default=0.0)

    # SCAN only supplies positions. Its displayed yaw follows the horizontal
    # tangent. Replace one Euler component at a time for diagnosis only.
    roll, pitch, yaw = Rotation.from_quat(scan[3:]).as_euler("xyz")
    _, measured_pitch, measured_yaw = Rotation.from_quat(localized[3:]).as_euler("xyz")
    with_pitch = Rotation.from_euler("xyz", (roll, measured_pitch, yaw)).as_quat()
    with_yaw = Rotation.from_euler("xyz", (roll, pitch, measured_yaw)).as_quat()
    return dict(scan=peak(scan[:3], scan[3:]), localization=peak(localized[:3], localized[3:]),
                truth=peak(truth[:3], truth[3:]), scan_xyz_localization_q=peak(scan[:3], localized[3:]),
                localization_xyz_scan_q=peak(localized[:3], scan[3:]),
                scan_with_localization_pitch=peak(scan[:3], with_pitch),
                scan_with_localization_yaw=peak(scan[:3], with_yaw))


def measure(folder, event, model, origin, poses, reference, truth):
    """Check the full native preview, including geometry beyond its next replacement."""
    path = folder / event["file"]
    data = np.loadtxt(path, skiprows=1, delimiter=",", ndmin=2)
    if (data.shape != (event["size"], 8) or len(data) < 2 or not np.isfinite(data).all()
            or data[0, 0] != 0 or not np.all(np.diff(data[:, 0]) > 0)
            or not np.allclose(np.linalg.norm(data[:, 4:], axis=1), 1, atol=1e-4)):
        raise ValueError(f"Invalid local trajectory in {path}.")
    trace = folder / "analysis" / path.name
    info = check_path(model, origin, data[:, 1:], trace)
    # Use the last published localization available at the native trajectory
    # start, never the planning goal or a geometrically fitted reference.
    index = np.searchsorted(poses[:, 0], event["start_s"], side="right") - 1
    if index < 0:
        raise ValueError("Missing localization before SCAN trajectory.")
    gap = np.linalg.norm(data[0, 1:4] - poses[index, 1:4])
    initial = start_contacts(model, origin, data[0, 1:], poses[index, 1:], truth[round(event["start_s"] * 1e9)])
    info.update(event, pose_s=float(poses[index, 0]), gap_m=float(gap), duration_s=float(data[-1, 0]),
                start_overlap_m=initial,
                dz_m=float(data[-1, 3] - data[0, 3]), trace=f"analysis/{path.name}")
    # Assign the geometric check samples a time by interpolating the original
    # timed polyline. Use the observer's receipt order for replacement and stop.
    arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(data[:, 1:4], axis=0), axis=1))]
    with trace.open() as stream:
        rows = list(csv.DictReader(stream))
    distances = np.array([float(row["s_m"]) for row in rows])
    offsets = np.interp(distances, arc, data[:, 0])
    expires = min(event["replaced_s"], event["start_s"] + data[-1, 0])
    active = (event["time_s"] <= event["start_s"] + offsets) & (event["start_s"] + offsets < expires)
    contacts = np.array([float(row["box_overlap_m"]) > 0 for row in rows])
    window = np.array([event["time_s"], expires]) - event["start_s"]
    active_arc = np.interp(window, data[:, 0], arc)
    info.update(length_m=float(arc[-1]), active_length_m=max(0.0, float(active_arc[1] - active_arc[0])),
                advance_m=projected_advance(reference[:, :3], data[[0, -1], 1:4]),
                first_hit_m=float(distances[contacts][0]) if contacts.any() else None,
                first_half_hit=bool(contacts[distances <= 0.5].any()),
                first_meter_hit=bool(contacts[distances <= 1].any()),
                active_samples=int(active.sum()), active_hits=int((contacts & active).sum()))
    samples = []
    for row, offset, valid in zip(rows, offsets, active, strict=True):
        samples.append([*(round(float(row[k]), 6) for k in (
            "map_x", "map_y", "map_z", "ground_distance_m", "box_overlap_m", "whole_body_overlap_m",
        )), round(float(offset), 3), bool(valid)])
    return info, samples


def counts(cases):
    """Count requests separately from the number of complete and overlapping previews."""
    first = [case["curves"][0] for case in cases if case["curves"]]
    curves = [curve for case in cases for curve in case["curves"]]
    return dict(cases=len(cases), global_paths=sum(case["size"] > 0 for case in cases),
                produced=len(first), first_base_clear=sum(c["n_base_contacts"] == 0 for c in first),
                first_meter_hit=sum(c["first_meter_hit"] for c in first),
                first_active_hit=sum(c["active_hits"] > 0 for c in first),
                first_active_sampled=sum(c["active_samples"] > 0 for c in first),
                any_active_hit=sum(any(c["active_hits"] for c in case["curves"]) for case in cases),
                first_whole_clear=sum(c["n_whole_body_contacts"] == 0 for c in first),
                all_base_clear=sum(bool(case["curves"]) and all(c["n_base_contacts"] == 0 for c in case["curves"])
                                   for case in cases),
                previews=len(curves), base_clear=sum(c["n_base_contacts"] == 0 for c in curves),
                whole_clear=sum(c["n_whole_body_contacts"] == 0 for c in curves))


def score(root, folder=None):
    """Validate the recorded streams and generate JSON, CSV traces and a portable report."""
    folder = folder or root / "local"
    (folder / "analysis").mkdir(exist_ok=True)
    global_events = read_events(root / "events.jsonl")
    local_events = read_events(folder / "events.jsonl")
    global_checks = json.loads((root / "analysis/planning_checks.json").read_text())
    metrics = json.loads((root / "dog_floors/metrics.json").read_text())
    model, origin = collision_scene(recorded_height=metrics["map_base_height_m"])
    truth = trajectory(origin, metrics["initial_base_height_m"] - metrics["map_base_height_m"])
    poses = np.loadtxt(root / "dog_floors/pose.tum")
    windows = match_windows(global_events, local_events, metrics["duration_s"])
    profile = yaml.safe_load((folder / "experiment.yaml").read_text())
    tron2 = profile["algorithm"] == "scan_planner_tron2"
    log = (folder / "scan.log").read_text(errors="replace")
    diagnostics = tron2_diagnostics(log) if tron2 else community_dispatches(log)
    for window in windows.values():
        window["workers" if tron2 else "dispatches"] = [
            d for d in diagnostics if window["start_s"] <= d["body_s"] < window["stop_s"]]
    results, plots, totals = {}, {}, {}
    for key, plan in global_checks["results"].items():
        case = windows.get(key, dict(size=0, states=[], curves=[]))
        if bool(case["size"]) != (plan["status"] == "succeeded"):
            raise ValueError(f"Inconsistent global status for {key}.")
        group = ("probe" if key in ("before_loss", "recovery") else
                 next((g for g in ("floor", "turn", "entrance") if key.startswith(g)), "flight"))
        events = case.pop("curves")
        case.update(group=group, curves=[], request_s=plan["request_s"], goal=plan["goal"],
                    global_contacts=plan.get("n_base_contacts"), first_delay_s=None)
        plots[key] = {"global": [], "local": []}
        if case["size"]:
            reference = np.loadtxt(root / "paths" / f"{key}.csv", delimiter=",", skiprows=1, ndmin=2)
            plots[key]["global"] = reference[:, :3].round(4).tolist()
            for worker in case.get("workers", []):
                index = np.argmin(np.abs(poses[:, 0] - worker["body_s"]))
                if not worker["rejected"] and abs(poses[index, 0] - worker["body_s"]) < 1e-6:
                    worker["dispatch_projection"] = dispatch_projection(reference, poses[index, 1:4])
        for event in events:
            info, samples = measure(folder, event, model, origin, poses, reference, truth)
            if not case["curves"]:
                points = np.asarray(samples)[:, :3]
                info["deviation_m"] = path_deviation(reference[:, :3], points)
                info["start_shift_m"] = float(np.linalg.norm(points[0] - reference[0, :3]))
            case["curves"].append(info)
            plots[key]["local"].append(samples)
        if events:
            case["first_delay_s"] = round(events[0]["time_s"] - case["start_s"], 4)
        results[key] = case
    for group in ("floor", "flight", "turn", "entrance", "all"):
        totals[group] = counts([case for case in results.values() if case["group"] != "probe"
                                and group in ("all", case["group"])])
    probe = global_checks["recovery"]
    interruption = [e for e in local_events if probe["lost_s"] <= e["time_s"] < probe["tracking_s"]]
    empty = {e["event"] for e in interruption if e.get("size") == 0}
    withdrawal = (empty == {"path", "trajectory"} and not any(e.get("size") for e in interruption)
                  and any(e.get("state") == "waiting_for_localization" for e in interruption))
    summary = dict(algorithm=profile["algorithm"], totals=totals, loss_empty=withdrawal, results=results)
    (folder / "analysis/summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    # Only draw the stairwell structure. Collision tests above include the full scene.
    structure = {}
    for index in (0, 434, 532, *range(412, 434), *range(510, 532)):
        geom = model.geom(f"stairwell_{index:04d}")
        center = geom.pos - origin
        structure[index] = np.r_[center - geom.size, center + geom.size].round(5).tolist()
    payload = json.dumps(dict(**summary, plots=plots, structure=structure), allow_nan=False, separators=(",", ":"))
    template = Path(__file__).with_name("stairwell_scan.html").read_text()
    (folder / "index.html").write_text(template.replace("__SCAN_DATA__", payload.replace("<", "\\u003c")))
    print(json.dumps(totals, indent=2))
    return summary


def summarize(name, folder, summary):
    """Summarize regular queries without rewarding missing or short previews."""
    settings = yaml.safe_load((folder / "algorithm.yaml").read_text())
    params = settings["scan_planner_node"]["ros__parameters"]
    # Native diagnostics include both probes and can help spot discovery problems.
    log = (folder / "scan.log").read_text(errors="replace")
    cases = [case for case in summary["results"].values() if case["group"] != "probe"]
    first = [case["curves"][0] for case in cases if case["curves"]]

    def typical(values):
        """Report the median of observed values only."""
        return round(median(values), 4) if values else None

    algorithm = summary.get("algorithm", "scan_planner")
    dispatches = [case["dispatches"][0] for case in cases if case.get("dispatches")]
    return dict(name=name, algorithm=algorithm, horizon=params["fsm.planning_horizon"],
                spacing=settings.get("adapter", {}).get("reference_spacing_m", 0.0),
                dispatched=len(dispatches), first_accepted=sum(d["acceptance_wall_s"] is not None for d in dispatches),
                mismatch=sum(d["mismatch"] for d in dispatches),
                input_points=sum(d["points"] for d in dispatches), original_points=sum(d["original"] for d in dispatches),
                acceptance_wall_s=typical([d["acceptance_wall_s"] for d in dispatches
                                           if d["acceptance_wall_s"] is not None]),
                deviation_m=typical([c["deviation_m"] for c in first if "deviation_m" in c]),
                replan=params["fsm.thresh_replan"], max_vel=params["manager.max_vel"], max_acc=params["manager.max_acc"],
                collision=params["optimization.lambda_collision"],
                fitness=params["optimization.lambda_fitness"], clearance=params["optimization.dist0"],
                up=params["grid_map.obstacles_inflation_z_up"], **summary["totals"]["all"],
                half_hit=sum(c["first_half_hit"] for c in first),
                full_meter=sum(c["length_m"] >= 1 for c in first),
                clear_meter=sum(c["length_m"] >= 1 and not c["first_meter_hit"] for c in first),
                forward_meter=sum(c["length_m"] >= 1 and not c["first_meter_hit"] and c["advance_m"] >= 1
                                  for c in first),
                backwards=sum(c["advance_m"] < -0.05 for c in first),
                blocked=sum("blocked" in case["states"] for case in cases),
                failed=sum("failed" in case["states"] for case in cases),
                rejected=sum(any(w["rejected"] for w in c.get("workers", [])) for c in cases),
                accepted_log=log.count("Reference path accepted") + len(
                    re.findall(r"Accepted \d+/\d+ reference waypoints", log)),
                no_odom_log=log.count("no odom."), rejected_log=log.count("Reject reference path:"),
                sampled=sum(any(c["active_samples"] for c in case["curves"]) for case in cases),
                delay_s=typical([case["first_delay_s"] for case in cases if case["curves"]]),
                length_m=typical([c["length_m"] for c in first]), advance_m=typical([c["advance_m"] for c in first]),
                active_m=typical([c["active_length_m"] for c in first]), loss_empty=summary["loss_empty"])


def common_samples(cases):
    """Select identical query IDs with at least one active sample in every trial."""
    first = next(iter(cases.values()))
    return [key for key in first if all(trial[key]["sampled"] for trial in cases.values())]


def evaluate(root):
    """Compare SCAN trials from one replay using their saved parameter snapshots."""
    from tune_scan import trial_settings

    rows, cases = [], {}
    for name in trial_settings(root / "scan_trials.yaml"):
        folder = root / f"local_{name}"
        summary = score(root, folder)
        rows.append(summarize(name, folder, summary))
        cases[name] = {}
        for key, case in summary["results"].items():
            if case["group"] == "probe":
                continue
            first = case["curves"][0] if case["curves"] else {}
            cases[name][key] = dict(first_hit_m=first.get("first_hit_m"), length_m=first.get("length_m"),
                                    deviation_m=first.get("deviation_m"), start_shift_m=first.get("start_shift_m"),
                                    dispatches=case.get("dispatches", []),
                                    advance_m=first.get("advance_m"), delay_s=case["first_delay_s"],
                                    failed="failed" in case["states"], workers=case.get("workers", []),
                                    blocked="blocked" in case["states"], global_contacts=case["global_contacts"],
                                    sampled=any(c["active_samples"] for c in case["curves"]),
                                    active_hit=any(c["active_hits"] for c in case["curves"]))
    common = common_samples(cases)
    for row in rows:
        trial = cases[row["name"]]
        row.update(common_sampled=len(common), common_hits=sum(trial[k]["active_hit"] for k in common))
    with (root / "comparison.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    payload = json.dumps(dict(rows=rows, cases=cases, common=common), indent=2, allow_nan=False)
    (root / "comparison.json").write_text(payload + "\n")
    template = Path(__file__).with_name("scan_comparison.html").read_text()
    (root / "comparison.html").write_text(template.replace("__TRIALS__", payload.replace("<", "\\u003c")))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="Completed joint benchmark directory.")
    output = parser.parse_args().output.resolve()
    if (output / "scan_trials.yaml").is_file():
        evaluate(output)
    else:
        score(output)
