"""Launch a configured D1 Max SLAM algorithm and its sensor data source."""

from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


_LIDAR_FRAMES = {"front": "rslidar_head", "rear": "rslidar_tail"}
_SIMULATION_FILES = {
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


def play_bag(profile, profile_path, input_topics):
    """Replay sensor inputs and choose a single ROS clock for the recording."""
    bag_path = profile.get("bag_path")
    if not isinstance(bag_path, str) or not bag_path.strip():
        raise ValueError("Set bag_path when the experiment source is bag.")
    bag = (profile_path.parent / Path(bag_path).expanduser()).resolve()
    if not bag.exists():
        raise ValueError(f"ROS bag not found: {bag}")

    clock = profile.get("bag_clock", "recorded")
    topics = [
        *input_topics, "/front_lidar/imu", "/rear_lidar/imu", "/tf", "/tf_static",
        "/d1_max_slam/ground_truth",
    ]
    command = ["ros2", "bag", "play", str(bag), "--delay", "1", "--disable-keyboard-controls"]
    if clock == "recorded":
        topics.append("/clock")
    elif clock == "generated":
        command.extend(["--clock", "100"])
    else:
        raise ValueError("bag_clock must be recorded or generated.")
    return ExecuteProcess(cmd=[*command, "--topics", *topics], output="screen")


def setup(context):
    """Resolve the experiment profile and launch its algorithm with one data source."""
    package = Path(get_package_share_directory("d1_max_slam"))
    profile_path = Path(LaunchConfiguration("experiment_config").perform(context)).expanduser().resolve()
    profile = read_mapping(profile_path)

    algorithm = profile.get("algorithm")
    if not isinstance(algorithm, str) or not re.fullmatch(r"[a-z][a-z0-9_]*", algorithm):
        raise ValueError("algorithm must be a lowercase algorithm name such as kiss_icp.")
    adapters = [
        path for path in (package / "launch/algorithms").glob(f"*/{algorithm}.launch.py")
        if path.is_file()
    ]
    if not adapters:
        raise ValueError(f"Unknown algorithm {algorithm!r}. Install its launch adapter.")
    if len(adapters) > 1:
        raise ValueError(f"Multiple launch adapters found for algorithm {algorithm!r}.")
    adapter = adapters[0]
    parameters = package / "config/algorithms" / f"{adapter.parent.name}.yaml"
    if not parameters.is_file():
        raise ValueError(f"Missing parameters for algorithm {algorithm!r} at {parameters}.")

    source = profile.get("source")
    if source not in ("simulation", "running_simulation", "bag", "robot"):
        raise ValueError("source must be simulation, running_simulation, bag, or robot.")
    lidar = profile.get("lidar")
    if lidar not in ("front", "rear", "dual"):
        raise ValueError("lidar must be front, rear or dual.")

    actions = []
    sides = tuple(_LIDAR_FRAMES) if lidar == "dual" else (lidar,)
    topics = {side: f"/{side}_lidar" for side in sides}
    base_frame = "base_link"
    simulated_topics = source in ("simulation", "running_simulation")
    if simulated_topics:
        lidar_config = LaunchConfiguration("lidar_config").perform(context)
        config = read_mapping(Path(lidar_config).expanduser())
        try:
            base_frame = config["base_frame"]
            topics = {side: config["lidars"][_LIDAR_FRAMES[side]]["topic"] for side in sides}
        except (KeyError, TypeError) as error:
            raise ValueError(f"The simulation LiDAR configuration must define {lidar} and base_frame.") from error
        if any(not isinstance(value, str) or not value for value in (base_frame, *topics.values())):
            raise ValueError("Set nonempty strings for base_frame and the selected LiDAR topics.")
    if lidar == "dual":
        if topics["front"] == topics["rear"]:
            raise ValueError("Dual LiDAR fusion requires two distinct input topics.")
        topic = "/d1_max_slam/fused_lidar"
        actions.append(Node(
            package="d1_max_slam", executable="lidar_fusion", output="screen",
            parameters=[{"base_frame": base_frame, "use_sim_time": source != "robot"}],
            remappings=[*topics.items(), ("points", topic)],
        ))
    else:
        topic = topics[lidar]
    if source == "simulation":
        files = {key: LaunchConfiguration(key).perform(context) for key in _SIMULATION_FILES}
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(package / "launch/simulation.launch.py")),
            launch_arguments=files.items(),
        ))
    elif source == "bag":
        actions.append(play_bag(profile, profile_path, topics.values()))

    estimator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(adapter)),
        launch_arguments={
            "input_topic": topic,
            "base_frame": base_frame,
            "algorithm_config": str(parameters),
            "use_sim_time": "false" if source == "robot" else "true",
            "simulated_scans": "true" if simulated_topics else "false",
            # Recorded TF and the live robot may already publish the base frame's parent.
            "publish_odom_tf": "true" if simulated_topics else "false",
        }.items(),
    )
    environment = context.environment
    fastdds = environment.get("RMW_IMPLEMENTATION", "") in ("", "rmw_fastrtps_cpp", "rmw_fastrtps_dynamic_cpp")
    has_profile = environment.get("FASTRTPS_DEFAULT_PROFILES_FILE") or environment.get("FASTDDS_DEFAULT_PROFILES_FILE")
    if source != "robot" and fastdds and not has_profile:
        # Use an experiment-scoped transport profile for the full-resolution point clouds.
        transport = SetEnvironmentVariable(
            "FASTRTPS_DEFAULT_PROFILES_FILE", str(package / "config/fastdds_pointcloud.xml"),
        )
        return [GroupAction(actions=[transport, estimator, *actions])]
    return [estimator, *actions]


def generate_launch_description():
    """Expose the experiment profile and the existing simulation file overrides."""
    package = Path(get_package_share_directory("d1_max_slam"))
    return LaunchDescription([
        DeclareLaunchArgument(
            "experiment_config", default_value=str(package / "config/experiments/kiss_icp.yaml"),
            description="YAML profile selecting the algorithm, data source and LiDAR.",
        ),
        DeclareLaunchArgument(
            "slam_output", default_value="results/d1_max_slam/kiss_slam",
            description="Output directory for KISS-SLAM map and graph exports.",
        ),
        DeclareLaunchArgument(
            "map_publish_period_s", default_value="10.0",
            description="Time between KISS-SLAM global map updates, in seconds of scan time.",
        ),
        *(DeclareLaunchArgument(name, default_value=path) for name, path in _SIMULATION_FILES.items()),
        OpaqueFunction(function=setup),
    ])
