"""Launch the original or LimX prior-map pipeline behind the D1 interface."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from d1_max_slam.algorithms.fast_lio_localization.profile import (
    ORIGINAL, sensor_transforms, topic_prefix, validate_settings,
)
from d1_max_slam.localization import map_from_pcd, read_profile


def original_nodes(environment):
    """Resolve the private installation without sourcing a second identically named package."""
    if not environment.get("D1_SLAM_WS"):
        raise ValueError("Source scripts/d1_max_slam/env.sh before launching localization.")
    root = Path(environment["D1_SLAM_WS"]) / ORIGINAL
    install = root / "install"
    lib = install / "fast_lio_localization/lib"
    executables = lib / "fast_lio_localization"
    if not all((executables / name).is_file() for name in (
        "fastlio_mapping", "global_localization.py", "transform_fusion.py",
    )):
        raise ValueError("Build the original package with scripts/d1_max_slam/setup_fast_lio.sh --localization2.")
    paths = [str(lib), str(install / "livox_ros_driver2/lib"), str(root / "sdk-install/lib")]
    if environment.get("LD_LIBRARY_PATH"):
        paths.append(environment["LD_LIBRARY_PATH"])
    python = [str(root / "python")]
    if environment.get("PYTHONPATH"):
        python.append(environment["PYTHONPATH"])
    env = {"LD_LIBRARY_PATH": os.pathsep.join(paths), "PYTHONPATH": os.pathsep.join(python)}
    return executables, env


def setup(context, algorithm):
    """Bind Airy data, the physical mount and the prior map to the upstream nodes."""
    def value(name):
        """Resolve an argument inherited from the experiment launcher."""
        return LaunchConfiguration(name).perform(context)

    if value("lidar") != "front" or not value("imu_topic"):
        raise ValueError("FAST-LIO localization requires the front Airy and its IMU.")
    if value("timed_scans") != "true":
        raise ValueError("FAST-LIO requires timed scans. Use default, timing or motion.")
    experiment = Path(value("experiment_config"))
    profile = read_profile(experiment)
    config = Path(value("algorithm_config")).resolve()
    settings = read_profile(config)
    if profile["algorithm"] != algorithm:
        raise ValueError("The launch adapter must match the localization experiment.")
    validate_settings(settings, algorithm)
    original = algorithm == ORIGINAL
    prefix = topic_prefix(algorithm)
    if original:
        executables, env = original_nodes(context.environment)
    else:
        # Reject the original package if someone sourced it by hand.
        share = Path(get_package_share_directory("fast_lio_localization"))
        if not (share / "config/rs_fairy.yaml").is_file():
            raise ValueError("Load the TRON2 localization overlay with scripts/d1_max_slam/env.sh.")
    package = Path(get_package_share_directory("d1_max_slam"))
    mount = package / "config/calibration/d1_max_lidar.yaml"
    if "lidar_extrinsics" in profile:
        mount = experiment.parent / Path(profile["lidar_extrinsics"]).expanduser()
    sensor = value("sensor")
    calibration = config.parent / Path(settings["sensor_config"]).expanduser()
    imu_from_lidar, imu_from_base = sensor_transforms(calibration, sensor, mount, value("base_frame"))
    map_from_native = map_from_pcd(profile["map"], Path(value("map_path")), imu_from_base)
    clock = value("use_sim_time") == "true"
    topic = value("input_topic")
    imu = value("imu_topic")
    actions = []
    if original or sensor == "simulation":
        remaps = [("scan", topic), ("points", prefix + "points")]
        if original:
            remaps.extend([("imu_in", imu), ("imu_out", prefix + "imu")])
            imu = prefix + "imu"
        actions.append(Node(
            package="d1_max_slam", executable="fast_lio_input", output="screen", on_exit=Shutdown(),
            parameters=[{"sensor": sensor, "use_sim_time": clock,
                         "robosense": not original, "localization2": original}],
            remappings=remaps,
        ))
        topic = prefix + "points"

    # Keep camera_init/body and LimX's duplicate map TF entirely private.
    private = [("/" + name, prefix + name) for name in (
        "tf", "tf_static", "Odometry", "cloud_registered", "cloud_registered_body",
        "Laser_map", "cloud_effected", "path", "initialpose", "map_to_odom",
        "corrected_current_pcd", "cur_scan_in_map", "submap", "localization", "pose_stamped",
    )]
    lio = settings["lio"]
    lio["common"].update(lid_topic=topic, imu_topic=imu)
    lio["mapping"].update(extrinsic_T=imu_from_lidar[:3, 3].tolist(),
                          extrinsic_R=imu_from_lidar[:3, :3].ravel().tolist())
    # The upstream yaw-only correction cannot represent the pitched Airy mount.
    native = {} if original else {"frame_id": "pcd", "base_yaw_offset_deg": 0.0}
    fusion = {} if original else {**native, "z_offset": 0.0, "publish_before_localization": False}
    for executable, parameters in (
        ("fastlio_mapping", lio),
        ("global_localization.py", {**settings["icp"], **native, "pcd_map_path": value("map_path")}),
        ("transform_fusion.py", fusion),
    ):
        target = ({"executable": str(executables / executable), "additional_env": env}
                  if original else {"package": "fast_lio_localization", "executable": executable})
        actions.append(Node(
            **target, output="screen", on_exit=Shutdown(),
            parameters=[{**parameters, "use_sim_time": clock}], remappings=private,
        ))

    actions.append(Node(
        package="d1_max_slam", executable="fast_lio_localization_adapter", output="screen", on_exit=Shutdown(),
        parameters=[{
            "use_sim_time": clock, "experiment_config": str(experiment),
            "map_frame": value("map_frame"), "base_frame": value("base_frame"),
            "map_path": value("map_path"), "map_voxel_size": settings["icp"]["map_voxel_size"],
            "map_from_pcd": map_from_native.ravel().tolist(),
            "imu_from_base": imu_from_base.ravel().tolist(), **settings["watchdog"],
        }],
    ))
    return actions


def description(algorithm):
    """Declare the localization adapter's common experiment inputs."""
    return LaunchDescription([
        *(DeclareLaunchArgument(name) for name in (
            "experiment_config", "algorithm_config", "map_path", "lidar", "input_topic",
            "imu_topic", "sensor", "map_frame", "base_frame", "use_sim_time", "timed_scans",
        )),
        OpaqueFunction(function=setup, args=[algorithm]),
    ])
