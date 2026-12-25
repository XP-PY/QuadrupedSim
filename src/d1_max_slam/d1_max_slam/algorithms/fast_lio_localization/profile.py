"""Validate FAST-LIO localization inputs and compute D1 Max frame corrections."""

import numpy as np

from d1_max_slam.lidar_extrinsics import LIDAR_FRAMES, load_extrinsics
from d1_max_slam.localization import read_profile


ORIGINAL = "fast_lio_localization2"
TRON2 = "tron2_localization"


def topic_prefix(algorithm):
    """Keep the two upstream pipelines separate from public localization topics."""
    return {ORIGINAL: "/d1_max_slam/fast_lio_localization2/", TRON2: "/d1_max_slam/tron2/"}[algorithm]


def upstream_seed(algorithm, map_from_pcd, map_from_base, imu_from_base, odom_from_base):
    """Convert the requested base pose to the transform consumed by each ICP node."""
    # Upstream registers a cloud already transformed into odometry coordinates.
    # LimX takes the current IMU pose and removes its own odometry internally.
    parent_from_base = odom_from_base if algorithm == ORIGINAL else imu_from_base
    return np.linalg.inv(map_from_pcd) @ map_from_base @ np.linalg.inv(parent_from_base)


def sensor_transforms(config, sensor, mount, base_frame):
    """Return IMU <- LiDAR and IMU <- base using the selected mapping calibration."""
    mapping = read_profile(config)[f"/fast_lio_{sensor}"]["ros__parameters"]["mapping"]
    translation = np.asarray(mapping["extrinsic_T"], dtype=float)
    rotation = np.asarray(mapping["extrinsic_R"], dtype=float).reshape(3, 3)
    if (translation.shape != (3,) or not np.isfinite(translation).all()
            or not np.allclose(rotation.T @ rotation, np.eye(3), rtol=0, atol=1e-6)
            or np.linalg.det(rotation) < 0):
        raise ValueError("Expected a rigid LiDAR-to-IMU transform.")
    imu_from_lidar = np.eye(4)
    imu_from_lidar[:3, :3] = rotation
    imu_from_lidar[:3, 3] = translation
    base_from_lidar = load_extrinsics(mount, base_frame)[LIDAR_FRAMES["front"]]
    return imu_from_lidar, imu_from_lidar @ np.linalg.inv(base_from_lidar)


def validate_settings(settings, algorithm=TRON2):
    """Reject incompatible sensor, writer, scan and registration settings."""
    lio, icp = settings["lio"], settings["icp"]
    parser = lio["preprocess"]
    expected = {ORIGINAL: 2, TRON2: 5}[algorithm]
    if (parser["lidar_type"], parser["scan_line"]) != (expected, 96):
        raise ValueError(f"{algorithm} requires lidar_type={expected} and scan_line=96.")
    if lio["feature_extract_enable"] or lio["point_filter_num"] < 1:
        raise ValueError("Use direct FAST-LIO with a positive point stride.")
    if lio["pcd_save"]["pcd_save_en"] or not lio["publish"]["scan_publish_en"]:
        raise ValueError("Prior-map localization requires scans enabled and map saving disabled.")
    if not 0 <= icp["localization_threshold"] < 1:
        raise ValueError("ICP fitness threshold must be in [0, 1).")
    for value in (icp["freq_localization"], icp["map_voxel_size"], icp["scan_voxel_size"],
                  settings["watchdog"]["odom_timeout_s"], settings["watchdog"]["correction_timeout_s"]):
        if not np.isfinite(value) or value <= 0:
            raise ValueError("Expected positive ICP frequency, voxel sizes and timeouts.")
    if settings["watchdog"]["correction_timeout_s"] <= 1 / icp["freq_localization"]:
        raise ValueError("The ICP timeout must exceed the requested update period.")
