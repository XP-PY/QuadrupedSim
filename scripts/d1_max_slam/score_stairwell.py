#!/usr/bin/env python3
"""Compare repeated D1 Max stairwell mapping runs in the starting sensor frame."""

import argparse
import base64
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from d1_max_slam.algorithms.fast_lio_localization.profile import sensor_transforms
from d1_max_slam.lidar_extrinsics import load_extrinsics
from evaluate_slam import load_tum_poses, map_metrics, trajectory_metrics


def write_pcd(path, xyz):
    """Write binary XYZ points in the common frame for external cloud viewers."""
    header = ("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {len(xyz)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(xyz)}\nDATA binary\n")
    with path.open("wb") as stream:
        stream.write(header.encode("ascii"))
        np.asarray(xyz, dtype="<f4").tofile(stream)


def read_pcd(path):
    """Map little-endian PCL binary coordinates without loading unused channels."""
    header = {}
    with path.open("rb") as stream:
        for line in stream:
            key, *values = line.decode("ascii").split()
            header[key] = values
            if key == "DATA":
                break
        offset = stream.tell()
    width = len(header["FIELDS"])
    if (header["DATA"] != ["binary"] or header["FIELDS"][:3] != list("xyz")
            or header["TYPE"] != ["F"] * width or header["SIZE"] != ["4"] * width
            or header["COUNT"] != ["1"] * width):
        raise ValueError(f"Unsupported binary XYZ layout in {path}.")
    count = int(header["POINTS"][0])
    if count < 1 or offset + count * width * 4 != path.stat().st_size:
        raise ValueError(f"Invalid PCD length in {path}.")
    return np.memmap(path, mode="r", dtype="<f4", offset=offset, shape=(count, width))[:, :3]


def reference_poses(folder):
    """Express dog_floors truth relative to the front sensor at rest, with level axes."""
    mount = load_extrinsics(folder / "extrinsics.yaml")["rslidar_head"]
    world = load_tum_poses(folder / "truth.tum")
    start, initial = world[min(world)]
    return {t: (initial.inv().apply(p - start) - mount[:3, 3], initial.inv() * r)
            for t, (p, r) in world.items()}


def motion_labels(truth):
    """Classify four staircase passages first, then turns, level travel and stops."""
    stamps = sorted(truth)
    t = np.asarray(stamps) * 1e-9
    pos = np.array([truth[k][0] for k in stamps])
    yaw = np.unwrap([truth[k][1].as_euler("ZYX")[0] for k in stamps])
    # A one-second difference smooths the gait component of head motion.
    i = np.arange(len(t))
    a, b = np.maximum(i - 5, 0), np.minimum(i + 5, len(t) - 1)
    speed = np.linalg.norm(pos[b] - pos[a], axis=1) / (t[b] - t[a])
    turn = abs(np.degrees(yaw[b] - yaw[a])) / (t[b] - t[a])
    labels = np.where(turn >= 20, "turn", np.where(speed >= 0.15, "level", "stop"))
    for begin, end, label in ((26, 46, "up12"), (81, 101, "up23"), (155, 175, "dn32"), (181, 201, "dn21")):
        labels[(t >= begin) & (t < end)] = label
    return dict(zip(stamps, labels, strict=True))


def rmse(values):
    """Compute RMS of a nonempty sequence of signed or unsigned errors."""
    return float(np.sqrt(np.mean(np.square(values))))


def trajectory(folder, truth, mount):
    """Rotate HKU axes into the common frame and transfer IMU poses to base_link."""
    _, imu_base = sensor_transforms(folder / "fast_lio.yaml", "simulation", mount, "base_link")
    imu_rotation = Rotation.from_matrix(imu_base[:3, :3])
    level = imu_rotation.inv() if folder.parent.name == "hku_cap" else Rotation.identity()
    raw = load_tum_poses(folder / "odometry.tum")
    body = {}
    for ns, (position, orientation) in raw.items():
        time = round(ns / 100_000_000) * 100_000_000
        if time not in truth or abs(ns - time) > 1_000_000 or time in body:
            raise ValueError(f"Off-grid or duplicate pose at {ns} in {folder}.")
        body[time] = (level.apply(position + orientation.apply(imu_base[:3, 3])),
                      level * orientation * imu_rotation)
    return level, body


def pose_errors(truth, body, labels, folder=None):
    """Score fixed-frame tracking and save a full grid including every missing pose."""
    metrics = trajectory_metrics(truth, body)[2]
    matched = sorted(body)
    err = np.array([body[t][0] - truth[t][0] for t in matched])
    norm = np.linalg.norm(err, axis=1)
    angles = Rotation.concatenate([truth[t][1].inv() * body[t][1] for t in matched])
    rpy = angles.as_euler("xyz", degrees=True)
    metrics.update(rmse_m=rmse(norm), p95_m=float(np.percentile(norm, 95)), max_m=float(norm.max()),
                   max_s=matched[norm.argmax()] / 1e9, last_m=float(norm[-1]), last_s=matched[-1] / 1e9,
                   z_rmse_m=rmse(err[:, 2]), angle_deg=rmse(np.degrees(angles.magnitude())),
                   rpy_rmse_deg=[rmse(col) for col in rpy.T])
    stages = {}
    names = np.array([labels[t] for t in matched])
    for name in ("level", "turn", "stop", "up12", "up23", "dn32", "dn21", "up", "dn"):
        select = np.char.startswith(names, name)
        if select.any():
            stages[name] = dict(n=int(select.sum()), rmse_m=rmse(norm[select]), max_m=float(norm[select].max()),
                                z_rmse_m=rmse(err[select, 2]), angle_deg=rmse(np.degrees(angles[select].magnitude())))
    metrics["stages"] = stages
    if folder:
        with (folder / "errors.csv").open("w") as stream:
            print("time_s,stage,truth_x,truth_y,truth_z,x,y,z,position_m,dz_m,roll_deg,pitch_deg,yaw_deg", file=stream)
            it = iter(range(len(matched)))
            for t in sorted(truth):
                fields = [np.nan] * 8
                if t in body:
                    j = next(it)
                    fields = [*body[t][0], norm[j], err[j, 2], *rpy[j]]
                print(t / 1e9, labels[t], *truth[t][0], *fields, sep=",", file=stream)
    return metrics


def runtime(folder, reference, body):
    """Match publisher and mapper events by sensor timestamp, retaining missing indices."""
    with (reference / "scans.csv").open() as stream:
        col = "hku_ns" if folder.parent.name == "hku_cap" else "tron2_ns"
        stamps = {int(row[col]): int(row["seq"]) for row in csv.DictReader(stream)}
    trace = {"scan": {}, "imu": {}, "odom": {}}
    with (folder / "trace.csv").open() as stream:
        for event, stamp, wall in csv.reader(stream):
            ns = int(stamp)
            key = stamps[ns] if event == "scan" else round(ns / (5_000_000 if event == "imu" else 100_000_000))
            if key in trace[event]:
                raise ValueError(f"Duplicate {event} event at {stamp}.")
            trace[event][key] = int(wall)
    n = len(stamps)
    scan, imu, odom = (trace[name] for name in ("scan", "imu", "odom"))
    if set(odom) != {t // 100_000_000 for t in body} or not odom.keys() <= scan.keys():
        raise ValueError(f"Inconsistent odometry publication and reception in {folder}.")
    dispatch = np.genfromtxt(folder / "dispatch.csv", delimiter=",", names=True, dtype=None)
    if not np.array_equal(dispatch["seq"], np.arange(1, n + 1)):
        raise ValueError("Incomplete playback.")
    sent = dispatch["sent_ns"]
    delay = np.array([(odom[i] - sent[i - 1]) / 1e6 for i in odom])
    compute = np.array([(odom[i] - scan[i]) / 1e6 for i in odom])
    intervals = np.diff(list(odom.values())) / 1e6
    late = (sent - dispatch["scheduled_ns"]) / 1e6
    with (folder / "timing.csv").open("w") as stream:
        print("end_s,late_ms,imu_received,scan_received,take_ms,response_ms,arrival_gap_ms,rss_mib", file=stream)
        last = None
        for i in range(1, n + 1):
            count = sum(j in imu for j in range(i * 20 - 19, i * 20 + 1))
            start = scan.get(i, np.nan)
            end = odom.get(i, np.nan)
            print(i / 10, late[i - 1], count, int(i in scan), (end - start) / 1e6, (end - sent[i - 1]) / 1e6,
                  (end - last) / 1e6 if last else np.nan, dispatch["rss_bytes"][i - 1] / 2**20, sep=",", file=stream)
            if i in odom:
                last = end
    result = json.loads((folder / "run.json").read_text())
    result.update(imu=len(imu), scans=len(scan), poses=len(odom),
                  missing_imu_s=[i / 200 for i in range(1, n * 20 + 1) if i not in imu],
                  missing_scan_s=[i / 10 for i in range(1, n + 1) if i not in scan],
                  missing_odom_s=[i / 10 for i in range(4, n + 1) if i not in odom],
                  first_s=min(odom) / 10, last_s=max(odom) / 10, max_interval_ms=float(intervals.max()),
                  max_interval_end_s=list(odom)[1 + intervals.argmax()] / 10,
                  max_imu_step_ms=int(np.diff(sorted(imu)).max()) * 5,
                  max_late_ms=float(late.max()), late_100ms=int((late > 100).sum()),
                  cpu_pct=float((dispatch["cpu_s"][-1] - dispatch["cpu_s"][0]) * 1e11 / (sent[-1] - sent[0])),
                  mapping_peak_mib=float(dispatch["rss_bytes"].max() / 2**20),
                  peak_mib=result["mapper_peak_kib"] / 1024)
    for key, values in [("take", compute), ("response", delay), ("late", late)]:
        result[f"{key}_ms"] = dict(zip(("median", "p95", "p99", "max"),
                                      np.percentile(values, [50, 95, 99, 100]).tolist(), strict=True))
    return result


def visits(truth, body):
    """Compare drift at repeated places with opposite headings and a small pose offset."""
    samples = {}
    for name, first, second in [("floor1", (5, 23), (205, 225)), ("floor3", (104, 124), (132, 153))]:
        a, b = [[t for t in body if start <= t / 1e9 <= end] for start, end in (first, second)]
        if not a or not b:
            continue
        dist, ix = cKDTree([truth[t][0] for t in b]).query([truth[t][0] for t in a])
        errors = [(body[t][0] - truth[t][0]) - (body[b[j]][0] - truth[b[j]][0])
                  for t, j, d in zip(a, ix, dist, strict=True) if d <= 0.08]
        if errors:
            samples[name] = {"pairs": len(errors), "rmse_m": rmse(np.linalg.norm(errors, axis=1)),
                             "z_rmse_m": rmse(np.asarray(errors)[:, 2])}
    return samples


def corridor(truth, body):
    """Measure relative floor heights at the same corridor station from body poses."""
    levels = []
    for floor in range(3):
        keys = [t for t in body if 16.5 <= truth[t][0][0] <= 18.5 and abs(truth[t][0][1]) < 0.3
                and abs(truth[t][0][2] - 3.5 * floor) < 0.15]
        levels.append(float(np.median([body[k][0][2] for k in keys])) if keys else None)
    return {"median_z_m": levels, "spacing_m": [b - a if a is not None and b is not None else None
                                               for a, b in zip(levels[:-1], levels[1:], strict=True)]}


def sensor_height(reference):
    """Recover the initial sensor height from this run's stationary first scan and mount."""
    base_z = np.loadtxt(reference / "truth.tum", max_rows=1, usecols=3)
    mount = load_extrinsics(reference / "extrinsics.yaml")["rslidar_head"]
    return float(base_z + mount[2, 3])


def geometry(xyz, origin_z):
    """Summarize longitudinal corridor heights and wall bands on the common grid."""
    x, y, z = xyz.T
    floors = []
    for floor in range(3):
        expected = 3.5 * floor - origin_z
        # Use the upper quartile to reduce contamination by the slab underside.
        zone = (x >= 2) & (x < 17) & (abs(y) < 0.65) & (abs(z - expected) < 1.35)
        strips = {}
        for key in range(2, 17):
            heights = z[zone & (x >= key) & (x < key + 1)]
            if len(heights) >= 10:
                strips[key] = float(np.percentile(heights, 75))
        valid = len(strips) >= 10
        slope = np.polyfit(list(strips), list(strips.values()), 1)[0] if valid else None
        # Stay inside two solid wall segments, away from door posts and openings.
        wall = ((x >= 2.2) & (x < 6.9)) | ((x >= 9.4) & (x < 14.4))
        wall &= (z > expected + 0.6) & (z < expected + 1.6) & (abs(abs(y) - 1.25) < 0.45)
        depths = abs(y[wall])
        floors.append({"strips": strips, "height_m": float(np.median(list(strips.values()))) if valid else None,
                       "slope_deg": float(np.degrees(np.arctan(slope))) if valid else None,
                       "wall_width_90_m": float(np.ptp(np.percentile(depths, [5, 95]))) if len(depths) else None})
    return floors


def stair_zone(points):
    """Select the stair flights and landing area in the shared map frame."""
    x, y, z = points.T
    return (x >= 22.1) & (x < 27) & (abs(y) < 2.2) & (z > -0.55) & (z < 6.6)


def grid(raw, level):
    """Retain one 10 cm cell center per occupied voxel without rescaling or fitting."""
    chunks = []
    key = np.dtype((np.void, 12))
    for i in range(0, len(raw), 500_000):
        xyz = level.apply(raw[i:i + 500_000])
        if not np.isfinite(xyz).all() or abs(xyz).max() >= 2e8:
            raise ValueError("Invalid or out-of-range PCD coordinates.")
        index = np.floor(xyz / 0.1).astype("<i4", order="C")
        chunks.append(np.unique(index.view(key)))
    cells = np.unique(np.concatenate(chunks)).view("<i4").reshape(-1, 3)
    return (cells + 0.5) * 0.1


def voxel_scores(reference, cells, radii):
    """Include exact 10 cm grid boundaries independently of the world coordinate."""
    # Meter subtraction can turn a two-cell gap into 0.20000000000000284.
    # Both clouds consist exclusively of 10 cm cell centers at this point.
    indices = [np.rint(points * 10 - 0.5) for points in (reference, cells)]
    rows = map_metrics(*indices, radii)
    for row in rows:
        row["threshold_m"] /= 10
    return rows


def compare_cloud(path, level, reference, origin_z):
    """Score all saved points, including any far outside the building."""
    raw = read_pcd(path)
    cells = grid(raw, level)
    write_pcd(path.with_suffix(".common.pcd"), cells)
    ref_stairs = reference[stair_zone(reference)]
    stairs = cells[stair_zone(cells)]
    distances = cKDTree(reference).query(cells)[0]
    return {
        "points": len(raw), "voxels": len(cells),
        "scores": voxel_scores(reference, cells, [1, 2, 3]),
        "meter_float_scores": map_metrics(reference, cells, [0.10, 0.20, 0.30]),
        "mean_m": float(np.mean(distances)), "median_m": float(np.median(distances)),
        "p95_m": float(np.percentile(distances, 95)),
        "stairs": voxel_scores(ref_stairs, stairs, [1, 2]) if len(stairs) else [],
        "meter_float_stairs": map_metrics(ref_stairs, stairs, [0.10, 0.20]) if len(stairs) else [],
        "geometry": geometry(cells, origin_z),
    }


def score_run(folder, truth, labels, reference):
    """Evaluate a complete raw run and retain results next to its inputs."""
    ref = folder.parents[1] / "reference"
    origin_z = sensor_height(ref)
    level, body = trajectory(folder, truth, ref / "extrinsics.yaml")
    result = dict(trajectory=pose_errors(truth, body, labels, folder), visits=visits(truth, body),
                  corridor=corridor(truth, body),
                  runtime=runtime(folder, ref, body), cloud=compare_cloud(folder / "map.pcd", level, reference, origin_z))
    if folder.parent.name == "tron2":
        result["pct"] = compare_cloud(folder / "map.pct-source.pcd", level, reference, origin_z)
    (folder / "metrics.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result, body


def pack(points, limit):
    """Encode a deterministic display subset in millimeters without changing scores."""
    if len(points) > limit:
        points = points[np.random.default_rng(43).choice(len(points), size=limit, replace=False)]
    return base64.b64encode(np.rint(points * 1000).astype("<i2").tobytes()).decode("ascii")


def display_cloud(common, raw=None, level=None):
    """Keep all staircase detail separate from the decimated building overview."""
    visible = common[(abs(common) < 31).all(axis=1)]
    parts = []
    raw = common if raw is None else raw
    for i in range(0, len(raw), 300_000):
        points = raw[i:i + 300_000]
        if level is not None:
            points = level.apply(points)
        x, y, z = points.T
        parts.append(points[(x > 21.6) & (x < 27.4) & (y > -1.93) & (y < -0.38) & (abs(z) < 8)])
    x, y, z = visible.T
    section = visible[(x > 21.6) & (x < 27.4) & (y > -1.93) & (y < -0.38) & (abs(z) < 8)]
    return {"points": pack(visible, 125_000), "detail": pack(np.concatenate(parts), 90_000),
            "cut": pack(section, 90_000)}


def report(root, summary, truth, reference):
    """Embed six linked tracks and clouds in a standalone offline viewer."""
    data = {"medians": summary["medians"], "truth": [p.round(4).tolist() for p, _ in truth.values()],
            "runs": {}, "reference": display_cloud(reference)}
    for name, metrics in summary["runs"].items():
        folder = root / name
        errors = np.genfromtxt(folder / "errors.csv", delimiter=",", names=True)
        timing = np.genfromtxt(folder / "timing.csv", delimiter=",", names=True)
        level, _ = trajectory(folder, truth, root / "reference/extrinsics.yaml")
        clouds = display_cloud(read_pcd(folder / "map.common.pcd"), read_pcd(folder / "map.pcd"), level)
        track = np.column_stack([errors[key] for key in "xyz"]).round(4)
        series = [errors["position_m"], errors["dz_m"], timing["response_ms"], timing["rss_mib"],
                  20 - timing["imu_received"]]
        data["runs"][name] = {
            **clouds, "corridor": metrics["corridor"], "visits": metrics["visits"],
            "trajectory": metrics["trajectory"], "runtime": metrics["runtime"], "cloud": metrics["cloud"],
            "track": [p.tolist() if np.isfinite(p).all() else None for p in track],
            "series": [[float(x) if np.isfinite(x) else None for x in row.round(4)] for row in series],
        }
    template = Path(__file__).with_name("stairwell_report.html").read_text()
    packed = json.dumps(data, separators=(",", ":"), allow_nan=False)
    (root / "index.html").write_text(template.replace("__STAIRWELL_DATA__", packed))


def score(root):
    """Compute per-run, common-time, and median results for three replay pairs."""
    analysis = root / "analysis"
    analysis.mkdir(exist_ok=True)
    ref = root / "reference"
    truth = reference_poses(ref)
    labels = motion_labels(truth)
    reference = (np.floor(read_pcd(ref / "reference.pcd").astype(float) / 0.1) + 0.5) * 0.1
    origin_z = sensor_height(ref)
    summary = {"reference": {"voxels": len(reference), "sensor_height_m": origin_z,
                             "geometry": geometry(reference, origin_z)}, "runs": {}}
    bodies = {}
    for i in (1, 2, 3):
        for name in ("hku_cap", "tron2"):
            key = f"{name}/run_{i}"
            row, bodies[key] = score_run(root / key, truth, labels, reference)
            summary["runs"][key] = row
            print(f"{key}: RMSE {row['trajectory']['rmse_m']:.3f} m, F1 {row['cloud']['scores'][1]['f_score']:.1%}",
                  flush=True)
    common = sorted(set.intersection(*(set(body) for body in bodies.values())))
    summary["common_frames"] = len(common)
    table = []
    for key, row in summary["runs"].items():
        fixed = row["trajectory"]
        perf = row["runtime"]
        same = pose_errors(truth, {k: bodies[key][k] for k in common}, labels)
        row["common"] = same
        cloud = row["cloud"]["scores"][1]
        table.append(dict(run=key, fixed_m=fixed["rmse_m"], common_m=same["rmse_m"], ate_m=fixed["ate_rmse_m"],
                          rpe_m=fixed["rpe_1s_translation_rmse_m"], rpe_deg=fixed["rpe_1s_rotation_rmse_deg"],
                          z_m=fixed["z_rmse_m"], angle_deg=fixed["angle_deg"], max_m=fixed["max_m"],
                          last_m=fixed["last_m"], precision=cloud["precision"], recall=cloud["recall"],
                          f1=cloud["f_score"], f1_10cm=row["cloud"]["scores"][0]["f_score"],
                          stairs_f1=row["cloud"]["stairs"][1]["f_score"] if row["cloud"]["stairs"] else 0,
                          stairs_f1_10cm=row["cloud"]["stairs"][0]["f_score"] if row["cloud"]["stairs"] else 0,
                          scans=perf["scans"], imu=perf["imu"], poses=perf["poses"], cpu_pct=perf["cpu_pct"],
                          peak_mib=perf["peak_mib"], response_p95_ms=perf["response_ms"]["p95"],
                          max_gap_ms=perf["max_interval_ms"], save_s=perf["save_s"]))
    summary["medians"] = {name: {k: float(np.median([r[k] for r in table if r["run"].startswith(name)]))
                                 for k in table[0] if k != "run"} for name in ("hku_cap", "tron2")}
    (analysis / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    with (analysis / "summary.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(table[0]))
        writer.writeheader()
        writer.writerows(table)
    report(root, summary, truth, reference)


def main():
    """Rescore all six completed trials without requiring a live ROS installation."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    score(parser.parse_args().directory.resolve())


if __name__ == "__main__":
    main()
