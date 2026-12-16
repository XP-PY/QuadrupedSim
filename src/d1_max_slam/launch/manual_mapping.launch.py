"""Show the interactive simulation and RViz, then start one estimator on request."""

from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, Shutdown,
)
from launch.events import IncludeLaunchDescription as IncludeEvent
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.ros_adapters import get_ros_node
from std_srvs.srv import Trigger
import yaml


def setup(context):
    """Resolve the scene and connect the start service to this launch session."""
    package = Path(get_package_share_directory("d1_max_slam"))
    profile_path = Path(LaunchConfiguration("experiment_config").perform(context)).expanduser().resolve()
    profile = yaml.safe_load(profile_path.read_text(encoding="utf-8"))
    if not isinstance(profile, dict) or profile.get("source") != "running_simulation":
        raise ValueError("Manual mapping requires source: running_simulation.")
    if not isinstance(profile.get("scene"), str) or not profile["scene"]:
        raise ValueError("Set scene to a scene YAML file in the manual experiment.")
    scene = Path(profile["scene"]).expanduser().resolve()
    if not scene.is_file():
        raise ValueError(f"Scene configuration not found: {scene}")
    algorithm = profile.get("algorithm")
    if algorithm not in ("kiss_slam", "kiss_icp"):
        raise ValueError("Manual mode supports kiss_slam and kiss_icp.")
    mapping = algorithm == "kiss_slam"
    odometry = "/kiss_slam/odometry" if mapping else "/kiss/odometry"
    frame = "map" if mapping else "odom_lidar"
    viewer_args = ["--scene-config", str(scene), "--viewer", frame, "--odometry-topic", odometry]
    viewer_args.extend(["--acquisition-profile", LaunchConfiguration("acquisition_profile")])
    remappings = [("/tf", "/d1_max_slam/view_tf")]
    if mapping:
        viewer_args.extend(["--save-service", "/kiss_slam/save_map"])
    else:
        remappings.append(("/kiss_slam/odometry", odometry))

    experiment = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(package / "launch/experiment.launch.py")),
        launch_arguments={
            "experiment_config": str(profile_path),
            "algorithm_config": LaunchConfiguration("algorithm_config").perform(context),
            "slam_output": LaunchConfiguration("slam_output").perform(context),
            "map_publish_period_s": "1.0",
        }.items(),
    )
    requested = False

    def start(_request, response):
        """Schedule the selected experiment once on the launch event loop."""
        nonlocal requested
        if not requested:
            requested = True
            event = IncludeEvent(LaunchDescription([experiment]))
            context.asyncio_loop.call_soon_threadsafe(context.emit_event_sync, event)
        response.success = True
        response.message = f"Starting {algorithm}"
        return response

    get_ros_node(context).create_service(Trigger, "/d1_max_slam/start_mapping", start)
    actions = []
    if not any(context.environment.get(key) for key in (
        "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE",
    )):
        actions.append(SetEnvironmentVariable(
            "FASTRTPS_DEFAULT_PROFILES_FILE", str(package / "config/fastdds_pointcloud.xml"),
        ))
    actions.extend([
        Node(
            package="rviz2", executable="rviz2", output="screen",
            arguments=["-d", str(package / "config/rviz/manual_mapping.rviz"), "-f", frame],
            remappings=remappings,
            parameters=[{"use_sim_time": True}],
        ),
        Node(
            package="d1_max_slam", executable="simulation", output="screen",
            arguments=viewer_args, additional_env={"MUJOCO_GL": "glfw"},
            on_exit=[Shutdown(reason="MuJoCo viewer closed")],
        ),
    ])
    return actions


def generate_launch_description():
    """Use the editable checkout profile and a fresh output directory per run."""
    session = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    return LaunchDescription([
        DeclareLaunchArgument(
            "experiment_config", default_value="src/d1_max_slam/config/experiments/manual_mapping.yaml",
        ),
        DeclareLaunchArgument("slam_output", default_value=f"results/d1_max_slam/manual_mapping/{session}"),
        DeclareLaunchArgument("acquisition_profile", default_value="default"),
        DeclareLaunchArgument("algorithm_config", default_value=""),
        OpaqueFunction(function=setup),
    ])
