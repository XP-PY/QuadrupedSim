#!/usr/bin/env python3
"""Prepare HKU cap maps and compare both localizers on dog_floors without ROS."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml
from d1_max_slam.algorithms.fast_lio_localization.profile import sensor_transforms
from scipy.spatial.transform import Rotation
from score_stairwell import read_pcd, rmse, write_pcd

BACKENDS = {"fast_lio_localization2": "fast_lio_localization2", "tron2": "tron2_localization"}
STAGES = {
    "start": (0, 26),
    "up12": (26, 46),
    "floor2": (46, 81),
    "up23": (81, 101),
    "floor3": (101, 155),
    "dn32": (155, 175),
    "landing": (175, 181),
    "dn21": (181, 201),
    "return": (201, 229),
}


def digest(path):
    """Return a file checksum for matching maps and scene inputs."""
    with path.open("rb") as stream:
        checksum = hashlib.sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            checksum.update(block)
    return checksum.hexdigest()


def prepare(source, root):
    """Rotate the original cap points into the benchmark axes at the same sensor origin."""
    inputs = source.parents[1] / "reference"
    scene = Path(__file__).resolve().parents[2] / "sim/scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell"
    recorded = json.loads((inputs / "inputs.json").read_text())
    hashes = recorded["sha256"]
    for name in ("scene.xml", "dog_floors.gt_200hz.tum"):
        if hashes[name] != digest(scene / name):
            raise ValueError(f"Source map uses a different {name}.")
    if json.loads((source / "run.json").read_text())["variant"] != "hku":
        raise ValueError("Supply an HKU cap benchmark run.")
    _, imu_base = sensor_transforms(
        source / "fast_lio.yaml", "simulation", inputs / "extrinsics.yaml", "base_link"
    )
    rotation = Rotation.from_matrix(imu_base[:3, :3]).inv()
    points = rotation.apply(read_pcd(source / "map.pcd")).astype("<f4")
    if not np.isfinite(points).all():
        raise ValueError("Non-finite points in the map.")
    outputs = [root / key / "map/map.pcd" for key in BACKENDS]
    if (root / "map_input.json").exists() or any(p.parent.exists() for p in outputs):
        raise FileExistsError("Choose a new result directory to keep existing maps intact.")
    for path in outputs:
        path.parent.mkdir(parents=True)
        write_pcd(path, points)
    origin = source.relative_to(Path.cwd()) if source.is_relative_to(Path.cwd()) else source.name
    info = {
        "source": str(Path(origin) / "map.pcd"),
        "stance": recorded.get("stance", "home"),
        "points": len(points),
        "rotation": rotation.as_matrix().tolist(),
        "source_sha256": digest(source / "map.pcd"),
        "map_sha256": digest(outputs[0]),
    }
    (root / "map_input.json").write_text(json.dumps(info, indent=2) + "\n")


def read_run(root, key):
    """Verify the map and fixed timestamps before comparing complete or partial tracks."""
    folder = root / key / "dog_floors"
    metrics = json.loads((folder / "metrics.json").read_text())
    errors = np.genfromtxt(folder / "errors.csv", names=True, delimiter=",")
    if (
        metrics["algorithm"] != BACKENDS[key]
        or metrics["route"] != "dog_floors"
        or metrics["map_sha256"] != digest(folder.parent / "map/map.pcd")
        or len(errors) != 2286
        or not np.allclose(errors["time_s"], np.arange(1, 2287) / 10)
        or np.isfinite(errors["tf_error_m"]).sum() != metrics["map_tf"]["fixed_frame"]["samples"]
    ):
        raise ValueError(f"Inconsistent localization records in {folder}.")
    return metrics, errors, yaml.safe_load((folder / "lidar.yaml").read_text())


def subset(errors, mask):
    """Score only actual TF observations, retaining the matched and expected counts."""
    valid = mask & np.isfinite(errors["tf_error_m"])
    out = {"expected": int(mask.sum()), "samples": int(valid.sum())}
    if valid.any():
        data = errors[valid]
        dist = data["tf_error_m"]
        out.update(
            rmse_m=rmse(dist),
            z_rmse_m=rmse(data["tf_z"] - data["truth_z"]),
            local_rmse_m=rmse(data["local_error_m"]),
            p95_m=float(np.percentile(dist, 95)),
            max_m=float(dist.max()),
            max_s=float(data["time_s"][dist.argmax()]),
            last_m=float(dist[-1]),
            last_s=float(data["time_s"][-1]),
            over_half_m=int((dist > 0.5).sum()),
            over_one_m=int((dist > 1).sum()),
        )
    return out


def summarize(root, previous):
    """Compare both backends on matched times, optionally including a previous map."""
    sources = {"current": root}
    if previous:
        sources["previous"] = previous
    results = {name: {k: read_run(path, k) for k in BACKENDS} for name, path in sources.items()}
    first, track, sensor = results["current"]["tron2"]
    if first["map_sha256"] != json.loads((root / "map_input.json").read_text())["map_sha256"]:
        raise ValueError("The tested map differs from the prepared input.")
    masks = {}
    for name, runs in results.items():
        if len({meta["map_sha256"] for meta, _, _ in runs.values()}) != 1:
            raise ValueError(f"Different prior maps within {name}.")
        for meta, frames, config in runs.values():
            if (
                sensor != config
                or any(first[k] != meta[k] for k in ("scene_sha256", "route_sha256"))
                or any(
                    not np.allclose(frames[f"truth_{k}"], track[f"truth_{k}"], rtol=0, atol=1e-6)
                    for k in "xyz"
                )
            ):
                raise ValueError("The route, truth or acquisition settings differ.")
        masks[name] = np.logical_and.reduce([np.isfinite(e["tf_error_m"]) for _, e, _ in runs.values()])
    summary, series = {}, {}
    common = np.logical_and.reduce(list(masks.values()))
    for name, runs in results.items():
        summary[name], series[name] = {}, {}
        for key, (meta, frames, _) in runs.items():
            t = frames["time_s"]
            summary[name][key] = {
                "metrics": meta,
                "all": subset(frames, np.ones(len(t), dtype=bool)),
                "same_map_common": subset(frames, masks[name]),
                "all_maps_common": subset(frames, common),
                "stages": {label: subset(frames, (t >= a) & (t < b)) for label, (a, b) in STAGES.items()},
            }
            values = [frames["tf_error_m"], frames["tf_z"] - frames["truth_z"], frames["local_error_m"]]
            series[name][key] = [
                [round(float(x), 5) if np.isfinite(x) else None for x in col] for col in values
            ]
    (root / "summary.json").write_text(json.dumps(summary, allow_nan=False, indent=2) + "\n")
    packed = json.dumps(
        {"runs": summary, "series": series, "stages": STAGES}, allow_nan=False, separators=(",", ":")
    )
    template = Path(__file__).with_suffix(".html").read_text()
    (root / "index.html").write_text(
        template.replace("__LOCALIZATION_DATA__", packed.replace("<", "\\u003c"))
    )


def main():
    """Prepare an empty output root or report existing dog_floors benchmark runs."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="Parent directory of both backend results.")
    options = parser.add_mutually_exclusive_group()
    options.add_argument("--prepare", type=Path, metavar="RUN", help="Rotate a full-resolution HKU cap map.")
    options.add_argument("--previous", type=Path, help="Also compare a prior pair of dog_floors results.")
    args = parser.parse_args()
    if args.prepare:
        prepare(args.prepare.resolve(), args.root)
    else:
        summarize(args.root, args.previous)


if __name__ == "__main__":
    main()
