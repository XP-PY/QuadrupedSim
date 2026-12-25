"""Launch the standalone SCAN adapter without a simulator or motion controller."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def planner_launch():
    """Forward the common experiment arguments to the SCAN runtime."""
    arguments = {"experiment_config": str, "algorithm_config": str, "use_sim_time": bool}
    return LaunchDescription([
        *(DeclareLaunchArgument(name) for name in arguments),
        Node(
            package="d1_max_slam", executable="scan_planner_adapter", output="screen", on_exit=Shutdown(),
            parameters=[{name: ParameterValue(LaunchConfiguration(name), value_type=kind)
                         for name, kind in arguments.items()}],
        ),
    ])
