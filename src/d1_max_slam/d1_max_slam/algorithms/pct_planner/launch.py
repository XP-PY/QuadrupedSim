"""Load the selected private PCT libraries only for the global planning adapter."""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context, *, source):
    """Resolve the private build before starting a planner for the requested map."""
    workspace = context.environment.get("D1_SLAM_WS")
    if not workspace:
        raise ValueError("Source scripts/d1_max_slam/env.sh before starting PCT.")
    root = Path(workspace) / "pct_planner" / source
    lib = root / "planner/lib"
    if not (root / "planner/scripts/planner_wrapper.py").is_file() or not list(lib.glob("ele_planner*.so")):
        flag = " --original" if source == "byangw" else ""
        raise ValueError(f"Build PCT with scripts/d1_max_slam/setup_pct_planner.sh{flag} first.")
    libraries = [
        str(lib / "3rdparty/gtsam-4.1.1/install/lib"),
        str(lib / "3rdparty/osqp/install/lib"),
        str(lib / "build/src/common/smoothing"),
        context.environment.get("LD_LIBRARY_PATH", ""),
    ]
    return [Node(
        package="d1_max_slam", executable="pct_planner_adapter", output="screen", on_exit=Shutdown(),
        additional_env={"LD_LIBRARY_PATH": os.pathsep.join(filter(None, libraries)), "PYTHONDONTWRITEBYTECODE": "1"},
        parameters=[{
            "pct_root": str(root),
            "experiment_config": ParameterValue(LaunchConfiguration("experiment_config"), value_type=str),
            "algorithm_config": ParameterValue(LaunchConfiguration("algorithm_config"), value_type=str),
            "map_path": ParameterValue(LaunchConfiguration("map_path"), value_type=str),
            "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
        }],
    )]


def planner_launch(source):
    """Expose the same launch contract as other global planning backends."""
    return LaunchDescription([
        *(DeclareLaunchArgument(name) for name in (
            "experiment_config", "algorithm_config", "map_path", "map_frame", "base_frame", "use_sim_time",
        )),
        OpaqueFunction(function=setup, kwargs={"source": source}),
    ])
