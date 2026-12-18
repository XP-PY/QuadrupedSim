"""Prepare immutable settings and translate ROS previews for robot mapping."""

from pathlib import Path
import shutil

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


CONFIG = Path("src/d1_max_slam/config")
KISS = "kiss_slam"
FAST = "fast_lio"
MODES = {KISS: (KISS,), FAST: (FAST,), "compare": (KISS, FAST)}


def read_config(path):
    """Read a trusted, repository-owned mapping profile."""
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def select_algorithms(mode, lidar):
    """Validate the dashboard selection before creating files or starting ROS."""
    if not isinstance(mode, str) or mode not in MODES:
        raise ValueError("Select kiss_slam, fast_lio or compare.")
    if lidar not in ("front", "dual") or (mode != KISS and lidar != "front"):
        raise ValueError("FAST-LIO and comparison require the front LiDAR.")
    return MODES[mode]


def prepare_run(directory, algorithm, lidar):
    """Snapshot one estimator's ROS profile and parameters in its own directory.

    Returns:
        The parameter file and the rotation from initial map axes to the
        forward, left and up axes used exclusively by the phone preview.
    """
    source = CONFIG / "experiments" / f"{algorithm}_robot.yaml"
    profile = read_config(source)
    profile["lidar"] = lidar or profile["lidar"]
    select_algorithms(algorithm, profile["lidar"])
    directory.mkdir(parents=True, exist_ok=True)
    if "lidar_extrinsics" in profile:
        mount = source.parent / Path(profile["lidar_extrinsics"]).expanduser()
        profile["lidar_extrinsics"] = "lidar_extrinsics.yaml"
        shutil.copyfile(mount, directory / profile["lidar_extrinsics"])
    (directory / "experiment.yaml").write_text(yaml.safe_dump(profile, sort_keys=False), encoding="utf-8")

    if algorithm == KISS:
        params = directory / "kiss.yaml"
        settings = read_config(CONFIG / "algorithms/kiss.yaml")[KISS]
        odometry = settings["ros__parameters"]["odometry"]
        odometry["preprocessing"].update(max_range=30.0, deskew=False)
        odometry["mapping"]["voxel_size"] = None
        params.write_text(yaml.safe_dump({KISS: settings}, sort_keys=False), encoding="utf-8")
        return params, np.eye(3)

    params = directory / "fast_lio.yaml"
    settings = read_config(CONFIG / "algorithms/fast_lio.yaml")
    # The dashboard captures registered scans outside the estimator. Never let
    # the upstream save service overwrite the session's independently built PCD.
    common = settings["/**"]["ros__parameters"]
    common["publish"].update(map_en=False, scan_publish_en=True)
    common["pcd_save"]["pcd_save_en"] = False
    params.write_text(yaml.safe_dump(settings, sort_keys=False), encoding="utf-8")
    extrinsics = settings["/fast_lio_robot"]["ros__parameters"]["mapping"]
    imu_from_lidar = np.reshape(extrinsics["extrinsic_R"], (3, 3))
    mount = read_config(CONFIG / "calibration/d1_max_lidar.yaml")
    base_from_lidar = np.asarray(mount["transforms"]["rslidar_head"])[:3, :3]
    return params, base_from_lidar @ imu_from_lidar.T


def preview_points(message, axes):
    """Sample finite XYZ from packed KISS or padded PCL fields for display only."""
    fields = {field.name: field for field in message.fields}
    if any(k not in fields or fields[k].datatype != 7 or fields[k].count != 1 for k in "xyz"):
        raise ValueError("Expected float32 XYZ fields in the map.")
    if message.height != 1 or not message.width or message.point_step < 12:
        raise ValueError("Expected a nonempty, unorganized map.")
    dtype = np.dtype({
        "names": list("xyz"),
        "formats": [">f4" if message.is_bigendian else "<f4"] * 3,
        "offsets": [fields[k].offset for k in "xyz"],
        "itemsize": message.point_step,
    })
    # Slice the original buffer before converting a potentially very large PCL map.
    points = np.frombuffer(message.data, dtype=dtype, count=message.width)
    sample = points[::(message.width + 99999) // 100000]
    xyz = np.column_stack([sample[k] for k in "xyz"])
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    return np.asarray(xyz @ axes.T, dtype="<f4").tobytes()


def preview_pose(position, quaternion, axes):
    """Rotate map coordinates and local heading into the same display basis."""
    rotation = axes @ Rotation.from_quat(quaternion).as_matrix() @ axes.T
    return (axes @ position).tolist(), float(np.arctan2(rotation[1, 0], rotation[0, 0]))


def check_export(directory, algorithm):
    """Reject empty exports and truncated binary maps before reporting success."""
    if algorithm == KISS:
        files = ["map.ply", "trajectory.tum", "odometry.tum"]
    else:
        files = ["map.pcd", "odometry.tum"]
    for filename in files:
        if not (directory / filename).stat().st_size:
            raise RuntimeError(f"Empty mapping output: {filename}")
    if algorithm == FAST:
        with (directory / "map.pcd").open("rb") as stream:
            header, marker, _ = stream.read(4096).partition(b"DATA binary\n")
            fields = {row[0]: row[1:] for row in map(bytes.split, header.splitlines()) if len(row) > 1}
            try:
                points = int(fields[b"POINTS"][0])
                sizes = map(int, fields[b"SIZE"])
                counts = map(int, fields[b"COUNT"])
                stride = sum(size * count for size, count in zip(sizes, counts, strict=True))
            except (ValueError, KeyError) as error:
                raise RuntimeError("Invalid FAST-LIO map header.") from error
            payload = stream.seek(0, 2) - len(header) - len(marker)
            if not marker or points <= 0 or stride <= 0 or payload != points * stride:
                raise RuntimeError("FAST-LIO did not write a complete binary map.")
