"""Launch TRON2 or the HKU baseline, bridging only incompatible point layouts."""

from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from d1_max_slam.algorithms.fast_lio.profile import matching_overlay, use_tron2, validate_settings
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def setup(context):
    """Validate the parser contract and select the recorded or simulated sensor geometry."""
    try:
        prefix = get_package_prefix("fast_lio")
    except PackageNotFoundError as error:
        raise RuntimeError("Build FAST-LIO with scripts/d1_max_slam/setup_fast_lio.sh and reload env.sh.") from error
    if not matching_overlay(prefix):
        raise RuntimeError("Wrong FAST-LIO overlay. Rebuild the selected variant and reload env.sh.")
    sensor = LaunchConfiguration("sensor").perform(context)
    name = f"fast_lio_{sensor}"
    parameters = Path(LaunchConfiguration("algorithm_config").perform(context)).expanduser().resolve()
    document = yaml.safe_load(parameters.read_text(encoding="utf-8"))
    settings = document["/**"]["ros__parameters"]
    validate_settings(settings)
    mapping = document[f"/{name}"]["ros__parameters"]["mapping"]
    if len(mapping["extrinsic_T"]) != 3 or len(mapping["extrinsic_R"]) != 9:
        raise ValueError("Provide a three-vector and a row-major 3x3 LiDAR-to-IMU rotation.")
    output = Path(LaunchConfiguration("slam_output").perform(context)).expanduser().resolve()
    target = output / settings["map_file_path"]
    target.parent.mkdir(parents=True, exist_ok=True)
    clock = LaunchConfiguration("use_sim_time").perform(context) == "true"
    dashboard = LaunchConfiguration("dashboard_topics").perform(context) == "true"
    # Keep dashboard service calls separate from any standalone mapper.
    outputs = [
        ("/Odometry", "/fast_lio/odometry"), ("/Laser_map", "/fast_lio/map"),
        ("/map_save", "/fast_lio/save_map"), ("/path", "/fast_lio/path"),
        ("/cloud_registered", "/fast_lio/cloud_registered"),
        ("/cloud_registered_body", "/fast_lio/cloud_registered_body"),
    ] if dashboard else []
    actions = []
    topic = LaunchConfiguration("input_topic").perform(context)
    if sensor == "simulation" or not use_tron2():
        # The robot already publishes the native XYZIRT layout consumed by LimX.
        bridge_topic = "/d1_max_slam/fast_lio/points" if use_tron2() else settings["common"]["lid_topic"]
        actions.append(Node(
            package="d1_max_slam", executable="fast_lio_input", output="screen",
            on_exit=Shutdown() if dashboard else None,
            parameters=[{"sensor": sensor, "use_sim_time": clock, "robosense": use_tron2()}],
            remappings=[("scan", topic), ("points", bridge_topic)],
        ))
        topic = bridge_topic
    overrides = {"use_sim_time": clock, "common.imu_topic": LaunchConfiguration("imu_topic"),
                 "common.lid_topic": topic, "map_file_path": str(target)}
    if use_tron2():
        pct = output / settings["pct_map_file_path"]
        if pct.resolve() == target.resolve():
            raise ValueError("TRON2 localization and PCT outputs must be distinct.")
        pct.parent.mkdir(parents=True, exist_ok=True)
        overrides["pct_map_file_path"] = str(pct)
    actions.append(Node(
        package="fast_lio", executable="fastlio_mapping", name=name, output="screen",
        remappings=outputs, on_exit=Shutdown() if dashboard else None,
        parameters=[str(parameters), overrides],
    ))
    return actions


def generate_launch_description():
    """Expose the upstream parameter file and the selected Airy input topics."""
    return LaunchDescription([
        DeclareLaunchArgument("input_topic"),
        DeclareLaunchArgument("imu_topic"),
        DeclareLaunchArgument("sensor", choices=["simulation", "robot"]),
        DeclareLaunchArgument("algorithm_config"),
        DeclareLaunchArgument("use_sim_time"),
        DeclareLaunchArgument("dashboard_topics", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("slam_output", default_value="results/d1_max_slam/fast_lio"),
        OpaqueFunction(function=setup),
    ])
