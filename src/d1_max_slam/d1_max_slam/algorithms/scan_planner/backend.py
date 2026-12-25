"""Translate map waypoints and native SCAN B-splines without running a controller."""

import math
import os
from pathlib import Path

import numpy as np
from scipy.interpolate import BSpline
import yaml

from d1_max_slam.local_planning import Trajectory


def native_runtime(algorithm):
    """Resolve the selected binary and libraries without mixing same-named ROS packages."""
    if algorithm not in ("scan_planner", "scan_planner_tron2"):
        raise ValueError(f"Unknown SCAN variant: {algorithm}.")
    if not os.environ.get("D1_SLAM_WS"):
        raise RuntimeError("Source scripts/d1_max_slam/env.sh before starting SCAN.")
    install = Path(os.environ["D1_SLAM_WS"]) / algorithm / "install"
    env = os.environ.copy()
    if algorithm == "scan_planner_tron2":
        # TRON2 uses a merged install. Keep its library search order private to the child.
        prefix = install
        for key, directory in (("LD_LIBRARY_PATH", prefix / "lib"), ("AMENT_PREFIX_PATH", prefix)):
            env[key] = os.pathsep.join(filter(None, (str(directory), env.get(key))))
    else:
        # env.sh sources the community overlay first when both are installed.
        prefix = install / "scan_planner"
    executable = prefix / "lib/scan_planner/scan_planner_node"
    if not os.access(executable, os.X_OK) or not executable.is_file():
        flag = " --tron2" if algorithm == "scan_planner_tron2" else ""
        raise FileNotFoundError(f"Missing {executable}. Run scripts/d1_max_slam/setup_scan_planner.sh{flag}.")
    return executable, env


def native_parameters(path, config, algorithm="scan_planner"):
    """Keep SCAN's reference mode and sensor interpretation consistent with the bridge."""
    params = yaml.safe_load(Path(path).read_text(encoding="utf-8"))["scan_planner_node"]["ros__parameters"]
    required = {"fsm.navi_mode": 3, "grid_map.body_height": 0.0, "grid_map.sensor_type": "lidar",
                "grid_map.need_extrinsic": False, "optimization.order": 3}
    if algorithm == "scan_planner_tron2":
        required.update({"fsm.reference_path_topic": "initial_path", "fsm.goal_status_topic": "local_goal_status"})
    elif "fsm.reference_path_topic" in params:
        raise ValueError("TRON2 parameters require the scan_planner_tron2 experiment.")
    for name, value in required.items():
        if params.get(name) != value or type(params[name]) is not type(value):
            raise ValueError(f"SCAN requires {name} = {value} for D1 Max base paths and sensor poses.")
    params["use_sim_time"] = config.use_sim_time
    params["grid_map.frame_id"] = config.map_frame
    params["grid_map.cloud_is_world"] = config.cloud_source == "registered"
    return params


def reference_spacing(path, algorithm):
    """Read the optional community input spacing separately from native ROS parameters."""
    profile = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    value = profile.get("adapter", {}).get("reference_spacing_m", 0.0)
    if type(value) not in (float, int) or not math.isfinite(value) or value < 0:
        raise ValueError("Expected finite nonnegative adapter.reference_spacing_m in meters.")
    if value and algorithm != "scan_planner":
        raise ValueError("Reference thinning is only available for the community SCAN planner.")
    return float(value)


def thin_reference(route, spacing_m):
    """Select original waypoints near uniform 3D arc intervals and preserve bends.

    Keep endpoints and restore the farthest omitted waypoint whenever a
    shortcut deviates by more than 25 mm from its original subpath. Test
    each subpath separately so overlapping flights cannot mask a deviation.
    """
    if not spacing_m or len(route) < 3:
        return route
    xyz = np.asarray(route, dtype=float)[:, :3]
    arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xyz, axis=0), axis=1))]
    if not arc[-1] or arc[-1] / spacing_m >= len(route) - 1:
        return route
    targets = np.linspace(0.0, arc[-1], math.ceil(arc[-1] / spacing_m) + 1)
    indices = np.searchsorted((arc[1:] + arc[:-1]) / 2, targets)
    indices[0], indices[-1] = 0, len(route) - 1
    keep = np.unique(indices)
    pending = list(zip(keep[:-1], keep[1:]))
    selected = set(keep)
    while pending:
        left, right = pending.pop()
        if right <= left + 1:
            continue
        chord = xyz[right] - xyz[left]
        delta = xyz[left + 1:right] - xyz[left]
        squared = chord @ chord
        if squared > 0:
            fraction = np.clip(delta @ chord / squared, 0.0, 1.0)
            delta -= fraction[:, None] * chord
        errors = np.linalg.norm(delta, axis=1)
        worst = int(np.argmax(errors))
        if errors[worst] > 0.025:
            middle = left + 1 + worst
            selected.add(middle)
            pending.extend(((left, middle), (middle, right)))
    return tuple(route[i] for i in sorted(selected))


def reference_waypoints(route, body):
    """Omit zero-length segments because SCAN prepends odometry and divides by segment time."""
    previous = body
    for pose in route:
        if math.dist(previous[:3], pose[:3]) > 1e-6:
            yield pose
            previous = pose


def sample_spline(start_ns, order, knots, controls, period_s):
    """Evaluate SCAN's native position curve over its full valid knot span.

    Returns:
        A sampled trajectory with tangent yaw for visualization, or None for
        a stationary emergency stop. SCAN does not publish target body attitudes.
    """
    points = np.asarray(controls, dtype=float)
    knots = np.asarray(knots, dtype=float)
    if (order != 3 or points.ndim != 2 or points.shape[1] != 3 or len(points) <= order
            or knots.shape != (len(points) + order + 1,) or not np.isfinite(points).all()
            or not np.isfinite(knots).all() or np.any(np.diff(knots) <= 0)):
        raise ValueError("Expected finite cubic SCAN control points and strictly increasing knots.")
    if np.max(np.abs(points - points[0])) < 1e-9:
        return None
    begin, end = knots[order], knots[len(points)]
    count = math.ceil((end - begin) / period_s)
    if not 1 <= count <= 10000:
        raise ValueError("SCAN trajectory duration or sampling period is out of range.")
    curve = BSpline(knots, points, order, extrapolate=False)
    times = np.linspace(begin, end, count + 1)
    positions = curve(times)
    tangent = curve(times, nu=1)[:, :2]
    moving = np.linalg.norm(tangent, axis=1) > 1e-7
    yaw = math.atan2(*tangent[moving][0, ::-1]) if moving.any() else 0.0
    poses = []
    for xyz, (vx, vy), valid in zip(positions, tangent, moving):
        if valid:
            yaw = math.atan2(vy, vx)
        poses.append((*xyz.tolist(), 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)))
    offsets = tuple(round(float(t - begin) * 1e9) for t in times)
    return Trajectory(start_ns, offsets, tuple(poses))
