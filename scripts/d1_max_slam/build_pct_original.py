#!/usr/bin/env python3
"""Run byangw's original CUDA tomography without starting the ROS 1 visualization node."""

import argparse
import hashlib
import os
from pathlib import Path
import pickle
import sys
from types import SimpleNamespace

import numpy as np
import yaml

DEFAULT = Path(__file__).resolve().parents[2] / "src/d1_max_slam/config/algorithms/pct_original_map.yaml"


def load_points(path):
    """Read finite XYZ points in the same float32 format as the upstream PCD reader."""
    try:
        import open3d as o3d
    except ImportError:
        from pypcd4 import PointCloud
        points = PointCloud.from_path(path).numpy(("x", "y", "z"))
    else:
        points = o3d.io.read_point_cloud(str(path)).points
    points = np.asarray(points, dtype=np.float32)
    if not len(points) or not np.isfinite(points).all():
        raise ValueError("Expected a nonempty finite PCD.")
    return np.ascontiguousarray(points)


def build(points, settings):
    """Apply the upstream grid bounds and call Tomogram.point2map once per configuration."""
    import cupy as cp
    scripts = Path(os.environ["D1_SLAM_WS"]) / "pct_planner/byangw/tomography/scripts"
    if str(scripts) not in sys.path:
        sys.path.insert(0, str(scripts))
    from tomogram import Tomogram

    schema = yaml.safe_load(DEFAULT.read_text())
    if settings.keys() != schema.keys() or any(settings[k].keys() != v.keys() for k, v in schema.items()):
        raise ValueError("Expected all map and trav fields from pct_original_map.yaml.")
    config = SimpleNamespace(**{name: SimpleNamespace(**fields) for name, fields in settings.items()})
    grid, trav = config.map, config.trav
    for section in settings.values():
        for key, value in section.items():
            if type(value) not in (float, int) or not np.isfinite(value) or (key != "ground_h" and value < 0):
                raise ValueError(f"Invalid original PCT map parameter: {key}.")
    if (type(trav.kernel_size) is not int or trav.kernel_size < 3 or not trav.kernel_size % 2
            or not 0 < trav.standable_ratio <= 1 or not 0 < trav.slope_max < np.pi / 2
            or not 0 < trav.interval_min <= trav.interval_free or min(grid.resolution, grid.slice_dh) <= 0):
        raise ValueError("Invalid support kernel, clearance, slope, resolution or slice spacing.")
    low, high = points.min(axis=0), points.max(axis=0)
    low[2] = grid.ground_h
    nx, ny = (int(np.ceil(span / grid.resolution)) + 4 for span in (high - low)[:2])
    nz = int(np.ceil((high[2] - low[2]) / grid.slice_dh))
    if nz < 1 or nx * ny * nz * 24 > cp.cuda.runtime.memGetInfo()[0] * 0.65:
        raise ValueError(f"Invalid or oversized tomography grid: {nx} x {ny} x {nz}.")
    center = (high[:2] + low[:2]) / 2
    h0 = low[2] + grid.slice_dh
    tomogram = Tomogram(config)
    tomogram.initMappingEnv(center, nx, ny, nz, h0)
    layers = tomogram.point2map(points)
    return {"data": np.stack(layers[:5]).astype(np.float16), "resolution": grid.resolution,
            "center": center, "slice_h0": h0, "slice_dh": grid.slice_dh,
            "build_parameters": settings, "source_point_count": len(points)}


def main():
    """Save a trusted local pickle with the exact map parameters and source digest."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pcd", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--config", type=Path, default=DEFAULT)
    args = parser.parse_args()
    result = build(load_points(args.pcd), yaml.safe_load(args.config.read_text()))
    result["source_pcd_sha256"] = hashlib.sha256(args.pcd.read_bytes()).hexdigest()
    with args.output.open("xb") as stream:
        pickle.dump(result, stream, protocol=pickle.HIGHEST_PROTOCOL)
    print(f"Saved {result['data'].shape[1]} slices from {result['source_point_count']} points.")


if __name__ == "__main__":
    main()
