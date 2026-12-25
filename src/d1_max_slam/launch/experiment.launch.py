"""Launch one D1 Max mapping, localization, global or local planning experiment."""

from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory
from d1_max_slam.algorithms.fast_lio.profile import config_name
from d1_max_slam.lidar_extrinsics import LIDAR_FRAMES, load_extrinsics
from d1_max_slam.scan_pairs import DEFAULT_PAIR_TOLERANCE_MS
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml


_SIMULATION_ARGS = {
    "acquisition_profile": "default",
    "model": "sim/robots/d1_max/scene.xml",
    "lidar_config": "sim/robots/d1_max/d1_max_lidar.yaml",
    "scene_config": "sim/scenes/d1_max_slam/config.yaml",
}


def read_mapping(path):
    """Read a YAML mapping or report which configuration could not be loaded."""
    try:
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f"Cannot load configuration {path}: {error}") from error
    if not isinstance(document, dict):
        raise ValueError(f"Expected a YAML mapping in {path}.")
    return document


def play_bag(profile, profile_path, input_topics, imu_topic=None):
    """Replay sensor inputs and choose a single ROS clock for the recording."""
    bag_path = profile.get("bag_path")
    if not isinstance(bag_path, str) or not bag_path.strip():
        raise ValueError("Set bag_path when the experiment source is bag.")
    bag = (profile_path.parent / Path(bag_path).expanduser()).resolve()
    if not bag.exists():
        raise ValueError(f"ROS bag not found: {bag}")

    clock = profile.get("bag_clock", "recorded")
    topics = list(input_topics)
    command = ["ros2", "bag", "play", str(bag), "--delay", "1", "--disable-keyboard-controls"]
    if imu_topic:
        topics.append(imu_topic)
    elif profile.get("task") != "localization":
        topics.extend(["/front_lidar/imu", "/rear_lidar/imu", "/tf", "/tf_static",
                       "/d1_max_slam/ground_truth"])
    if profile.get("bag_sensor") == "robot" and (imu_topic or profile.get("task") == "localization"):
        package = Path(get_package_share_directory("d1_max_slam"))
        command.extend(["--qos-profile-overrides-path", str(package / "config/fast_lio_bag_qos.yaml")])
    if clock == "recorded":
        topics.append("/clock")
    elif clock == "generated":
        command.extend(["--clock", "100"])
    else:
        raise ValueError("bag_clock must be recorded or generated.")
    return ExecuteProcess(cmd=[*command, "--topics", *topics], output="screen")


def pointcloud_actions(context, package, actions):
    """Reuse the simulation transport for large scans unless the operator supplied a profile."""
    environment = context.environment
    fastdds = environment.get("RMW_IMPLEMENTATION", "") in ("", "rmw_fastrtps_cpp", "rmw_fastrtps_dynamic_cpp")
    has_profile = environment.get("FASTRTPS_DEFAULT_PROFILES_FILE") or environment.get("FASTDDS_DEFAULT_PROFILES_FILE")
    if fastdds and not has_profile:
        transport = SetEnvironmentVariable(
            "FASTRTPS_DEFAULT_PROFILES_FILE", str(package / "config/fastdds_pointcloud.xml"),
        )
        return [GroupAction(actions=[transport, *actions])]
    return actions


def setup(context):
    """Launch a map-based planner or an estimator with its sensor inputs."""
    package = Path(get_package_share_directory("d1_max_slam"))
    profile_path = Path(LaunchConfiguration("experiment_config").perform(context)).expanduser().resolve()
    profile = read_mapping(profile_path)

    algorithm = profile.get("algorithm")
    if not isinstance(algorithm, str) or not re.fullmatch(r"[a-z][a-z0-9_]*", algorithm):
        raise ValueError("algorithm must be a lowercase algorithm name such as kiss_icp.")
    task = profile.get("task", "mapping")
    if task not in ("mapping", "localization", "global_planning", "local_planning"):
        raise ValueError("Set task to mapping, localization, global_planning or local_planning.")
    locating = task == "localization"
    pattern = f"*/{algorithm}.launch.py" if task == "mapping" else f"{algorithm}/{task}.launch.py"
    if task == "mapping" and algorithm in ("localization", "global_planning", "local_planning"):
        raise ValueError(f"Select a {algorithm} adapter with task: {algorithm}.")
    adapters = [
        path for path in (package / "launch/algorithms").glob(pattern)
        if path.is_file()
    ]
    if not adapters:
        raise ValueError(f"Unknown {task} algorithm {algorithm!r}. Install its launch adapter.")
    if len(adapters) > 1:
        raise ValueError(f"Multiple launch adapters found for algorithm {algorithm!r}.")
    adapter = adapters[0]
    override = LaunchConfiguration("algorithm_config").perform(context)
    default_name = config_name() if task == "mapping" and algorithm == "fast_lio" else f"{adapter.parent.name}.yaml"
    parameters = Path(override).expanduser() if override else package / "config/algorithms" / default_name
    if not parameters.is_file():
        raise ValueError(f"Missing parameters for algorithm {algorithm!r} at {parameters}.")

    dashboard = LaunchConfiguration("dashboard_topics").perform(context) == "true"
    if dashboard and task != "mapping":
        raise ValueError("The mapping dashboard only starts mapping experiments.")
    if task == "local_planning":
        from d1_max_slam.local_planning import local_config

        plan = local_config(profile, profile_path)
        local = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(adapter)),
            launch_arguments={
                "experiment_config": str(profile_path),
                "algorithm_config": str(parameters.resolve()),
                "use_sim_time": "true" if plan.use_sim_time else "false",
            }.items(),
        )
        return pointcloud_actions(context, package, [local]) if plan.use_sim_time else [local]
    if task == "global_planning":
        from d1_max_slam.global_planning import planning_config

        # The selected planner consumes a prepared map and poses. In particular,
        # it must not start a second simulator or bag player alongside localization.
        plan = planning_config(profile, profile_path, LaunchConfiguration("map_path").perform(context))
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(adapter)),
            launch_arguments={
                "experiment_config": str(profile_path),
                "algorithm_config": str(parameters.resolve()),
                "map_path": str(plan.map_path),
                "map_frame": plan.map_frame,
                "base_frame": plan.base_frame,
                "use_sim_time": "true" if plan.use_sim_time else "false",
            }.items(),
        )]

    from launch_ros.actions import Node

    source = profile.get("source")
    if source not in ("simulation", "running_simulation", "bag", "robot"):
        raise ValueError("source must be simulation, running_simulation, bag, or robot.")
    lidar = profile.get("lidar")
    if lidar not in ("front", "rear", "dual"):
        raise ValueError("lidar must be front, rear or dual.")
    if not locating and algorithm == "fast_lio" and lidar != "front":
        raise ValueError("FAST-LIO requires lidar: front with its own IMU and timed points.")

    actions = []
    sides = tuple(LIDAR_FRAMES) if lidar == "dual" else (lidar,)
    topics = {side: f"/{side}_lidar" for side in sides}
    base_frame = "base_link"
    map_frame = "map"
    simulated_topics = source in ("simulation", "running_simulation")
    if source == "robot" and not locating:
        base_frame = profile.get("base_frame", base_frame)
        map_frame = profile.get("map_frame", map_frame)
        if any(not isinstance(frame, str) or not frame.strip() for frame in (base_frame, map_frame)):
            raise ValueError("Set nonempty base_frame and map_frame strings for the robot.")
    if "lidar_extrinsics" in profile and not locating:
        path = profile["lidar_extrinsics"]
        if source != "robot" or not isinstance(path, str) or not path.strip():
            raise ValueError("lidar_extrinsics requires a file path and source: robot.")
        path = (profile_path.parent / Path(path).expanduser()).resolve()
        # Fail launch before starting a mapper that would wait indefinitely for invalid TF.
        load_extrinsics(path, base_frame)
        actions.append(Node(
            package="d1_max_slam", executable="static_lidar_tf", output="screen",
            on_exit=Shutdown() if dashboard else None,
            parameters=[{"base_frame": base_frame, "extrinsics_file": str(path),
                         "frames": [LIDAR_FRAMES[side] for side in sides]}],
        ))
    if simulated_topics:
        lidar_config = LaunchConfiguration("lidar_config").perform(context)
        config = read_mapping(Path(lidar_config).expanduser())
        try:
            base_frame = config["base_frame"]
            topics = {side: config["lidars"][LIDAR_FRAMES[side]]["topic"] for side in sides}
        except (KeyError, TypeError) as error:
            raise ValueError(f"The simulation LiDAR configuration must define {lidar} and base_frame.") from error
        if any(not isinstance(value, str) or not value for value in (base_frame, *topics.values())):
            raise ValueError("Set nonempty strings for base_frame and the selected LiDAR topics.")
    adapter_args = {}
    if locating:
        from d1_max_slam.localization import initial_pose, prior_map

        path, map_frame = prior_map(profile, profile_path, LaunchConfiguration("map_path").perform(context))
        initial_pose(profile.get("initial_pose"))
        base_frame = profile.get("base_frame", base_frame)
        sensor = profile.get("bag_sensor") if source == "bag" else ("simulation" if simulated_topics else "robot")
        if sensor not in ("simulation", "robot"):
            raise ValueError("Set bag_sensor to robot or simulation for localization playback.")
        imu_topic = profile.get("imu_topic")
        if "imu_topic" not in profile and lidar != "dual":
            if simulated_topics:
                selected = config["lidars"][LIDAR_FRAMES[lidar]]
                imu_topic = (selected.get("imu") or {}).get("topic")
            else:
                imu_topic = f"/{lidar}_lidar/imu"
        if imu_topic is not None and (not isinstance(imu_topic, str) or not imu_topic.strip()):
            raise ValueError("Set imu_topic to a nonempty ROS topic or null.")
        adapter_args = {
            "experiment_config": str(profile_path), "map_path": str(path), "lidar": lidar,
            "sensor": sensor, "imu_topic": imu_topic or "",
            "timed_scans": "true" if not simulated_topics or (
                LaunchConfiguration("acquisition_profile").perform(context) in ("default", "timing", "motion")
                and config.get("acquisition", {}).get("sweep_duration_s")
            ) else "false",
        }
    elif algorithm == "fast_lio":
        if simulated_topics:
            sensor = "simulation"
            front = config["lidars"][LIDAR_FRAMES["front"]]
            imu_topic = (front.get("imu") or {}).get("topic")
            acquisition = LaunchConfiguration("acquisition_profile").perform(context)
            if (acquisition not in ("default", "timing", "motion")
                    or not config.get("acquisition", {}).get("sweep_duration_s")):
                raise ValueError("FAST-LIO requires timed scans. Use default, timing or motion.")
        else:
            sensor = "robot" if source == "robot" else profile.get("bag_sensor")
            if sensor not in ("robot", "simulation"):
                raise ValueError("Set bag_sensor to robot or simulation for FAST-LIO timing and extrinsics.")
            imu_topic = read_mapping(parameters)["/**"]["ros__parameters"]["common"]["imu_topic"]
        if not isinstance(imu_topic, str) or not imu_topic.strip():
            raise ValueError("FAST-LIO requires the front Airy IMU topic.")
        adapter_args = {"sensor": sensor, "imu_topic": imu_topic}
    if lidar == "dual":
        if topics["front"] == topics["rear"]:
            raise ValueError("Dual LiDAR fusion requires two distinct input topics.")
        tolerance = profile.get("pair_tolerance_ms", DEFAULT_PAIR_TOLERANCE_MS)
        if type(tolerance) not in (int, float):
            raise ValueError("pair_tolerance_ms must be a number in milliseconds.")
        topic = "/d1_max_slam/fused_lidar"
        actions.append(Node(
            package="d1_max_slam", executable="lidar_fusion", output="screen",
            on_exit=Shutdown() if dashboard else None,
            parameters=[{"base_frame": base_frame, "use_sim_time": source != "robot",
                         "pair_tolerance_ms": float(tolerance)}],
            remappings=[*topics.items(), ("points", topic)],
        ))
    else:
        topic = topics[lidar]
    if source == "simulation":
        simulation_args = {key: LaunchConfiguration(key).perform(context) for key in _SIMULATION_ARGS}
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(package / "launch/simulation.launch.py")),
            launch_arguments=simulation_args.items(),
        ))
    elif source == "bag":
        actions.append(play_bag(profile, profile_path, topics.values(), adapter_args.get("imu_topic")))

    estimator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(adapter)),
        launch_arguments={
            **adapter_args,
            "slam_output": LaunchConfiguration("slam_output").perform(context) or f"results/d1_max_slam/{algorithm}",
            "input_topic": topic,
            "base_frame": base_frame,
            "map_frame": map_frame,
            "algorithm_config": str(parameters),
            "use_sim_time": "false" if source == "robot" else "true",
            "simulation_replay": "true" if source == "simulation" else "false",
            # Recorded TF and the live robot may already publish the base frame's parent.
            "publish_odom_tf": "true" if simulated_topics else "false",
        }.items(),
    )
    pipeline = [estimator, *actions]
    return pointcloud_actions(context, package, pipeline) if source != "robot" else pipeline


def generate_launch_description():
    """Expose the experiment profile and the existing sensor simulation overrides."""
    package = Path(get_package_share_directory("d1_max_slam"))
    return LaunchDescription([
        DeclareLaunchArgument(
            "experiment_config", default_value=str(package / "config/experiments/kiss_icp.yaml"),
            description="YAML profile selecting the task, algorithm and inputs.",
        ),
        DeclareLaunchArgument("algorithm_config", default_value="", description="Override the algorithm YAML."),
        DeclareLaunchArgument("map_path", default_value="", description="Override the localization or planning map."),
        DeclareLaunchArgument(
            "dashboard_topics", default_value="false", choices=["true", "false"],
            description="Isolate FAST-LIO topics and stop the dashboard job if any required node exits.",
        ),
        DeclareLaunchArgument(
            "slam_output", default_value="",
            description="Map output directory, defaulting to results/d1_max_slam/<algorithm>.",
        ),
        DeclareLaunchArgument(
            "map_publish_period_s", default_value="10.0",
            description="Time between KISS-SLAM global map updates, in seconds of scan time.",
        ),
        *(DeclareLaunchArgument(name, default_value=path) for name, path in _SIMULATION_ARGS.items()),
        OpaqueFunction(function=setup),
    ])
