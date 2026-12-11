"""Start the fixed Nova 5 and its wrist RGB-D camera for visual grasping."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from visual_grasping.simulation import extensions, tool_dimensions


def setup(context):
    """Launch the shared Nova 5 stack with the gripper, optical frame, and sensors."""
    package = Path(get_package_share_directory("visual_grasping"))
    moveit_path = Path(get_package_share_directory("dobot_nova5_moveit"))
    scene = Path(LaunchConfiguration("scene").perform(context)).expanduser().resolve()
    model = ET.parse(scene).getroot()
    tool_urdf, tool_srdf = extensions(model)
    tool = tool_dimensions(model)
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(moveit_path / "launch/simulation.launch.py")),
        launch_arguments={
            "scene": str(scene),
            "headless": LaunchConfiguration("headless"),
            "rviz": LaunchConfiguration("rviz"),
            "simulation_parameters": str(package / "config/simulation.yaml"),
            "urdf_extension": tool_urdf,
            "srdf_extension": tool_srdf,
            "extra_controllers": "gripper_controller",
            "initial_keyframe": "observe",
        }.items(),
    ), Node(
        package="visual_grasping", executable="gripper_width", output="screen",
        parameters=[{
            "minimum_opening_m": float(tool["min_gap_m"]),
            "maximum_opening_m": float(tool["max_gap_m"]),
        }],
    )]


def generate_launch_description():
    """Launch the supplied scene with optional simulation and RViz windows."""
    return LaunchDescription([
        DeclareLaunchArgument("scene", default_value="sim/scenes/nova5_tabletop/scene.xml"),
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        OpaqueFunction(function=setup),
    ])
