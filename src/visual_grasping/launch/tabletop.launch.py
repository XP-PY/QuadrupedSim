"""Start the fixed Nova 5 and its wrist RGB-D camera for visual grasping."""

import math
from pathlib import Path
from tempfile import NamedTemporaryFile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, Shutdown,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from visual_grasping.configuration import CAMERA_MODELS, TABLETOP_DIR, resolve_camera_model
from visual_grasping.evaluation.motion import prepare_motion_scene
from visual_grasping.sensors.gemini305 import Gemini305
from visual_grasping.simulation import extensions, tool_dimensions


def camera_setup(context, package, model, motion_tests=False):
    """Route raw frames through the sensor node only when effects are enabled."""
    mode = resolve_camera_model(model, LaunchConfiguration("camera_model").perform(context))
    source = package / "config/simulation.yaml"
    force = LaunchConfiguration("force_closure").perform(context) == "true"
    if not motion_tests and not force and mode == "ideal" and resolve_camera_model(model, "auto") == "ideal":
        return source, []
    config = Path(LaunchConfiguration("camera_config").perform(context)).expanduser().resolve()
    settings = yaml.safe_load(config.read_text(encoding="utf-8"))
    rate = float(settings["publish_rate_hz"])
    if not math.isfinite(rate) or rate <= 0:
        raise ValueError("Camera publish_rate_hz must be finite and positive.")
    params = yaml.safe_load(source.read_text(encoding="utf-8"))
    plugins = params["/**"]["ros__parameters"]["mujoco_plugins"]
    if force:
        plugins["pad_forces"] = {"type": "visual_grasping/PadForces"}
    if motion_tests:
        plugins["motion"] = {"type": "visual_grasping/EvaluationMotion"}
    plugin = plugins["wrist_rgbd"]
    plugin["camera_publish_rate"] = rate
    actions = []
    if mode == "gemini305":
        Gemini305(settings[mode])
        camera = plugin["wrist_camera"]
        for key in ("info_topic", "image_topic", "depth_topic"):
            camera[key] = camera[key].replace("/wrist_camera/", "/wrist_camera/raw/")
        actions.append(Node(
            package="visual_grasping", executable="gemini305_camera", output="screen",
            parameters=[{"config": str(config), "use_sim_time": True}],
            on_exit=Shutdown(reason="The wrist camera exited."),
        ))
    with NamedTemporaryFile(mode="w", prefix="wrist-camera-", suffix=".yaml", delete=False) as stream:
        yaml.safe_dump(params, stream)
        path = Path(stream.name)

    def cleanup(context):
        """Remove only the plugin parameter file created by this launch."""
        path.unlink(missing_ok=True)

    actions.insert(0, RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])))
    return path, actions


def moving_scene(model, directory, actions):
    """Add two prescribed axes to a private scene without changing the robot description."""
    prepare_motion_scene(model, directory)
    with NamedTemporaryFile(prefix="motion-trial-", suffix=".xml", delete=False) as stream:
        ET.ElementTree(model).write(stream, encoding="utf-8")
        path = Path(stream.name)

    def cleanup(context):
        """Release this launch's private scene when the simulator shuts down."""
        path.unlink(missing_ok=True)

    actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])))
    return path


def setup(context):
    """Launch the shared Nova 5 stack with the gripper, optical frame, and sensors."""
    package = Path(get_package_share_directory("visual_grasping"))
    moveit_path = Path(get_package_share_directory("dobot_nova5_moveit"))
    scene = Path(LaunchConfiguration("scene").perform(context)).expanduser().resolve()
    model = ET.parse(scene).getroot()
    tool_urdf, tool_srdf = extensions(model, scene.parent)
    tool = tool_dimensions(model)
    motion_tests = LaunchConfiguration("motion_tests").perform(context) == "true"
    params, camera_actions = camera_setup(context, package, model, motion_tests)
    if motion_tests:
        scene = moving_scene(model, scene.parent, camera_actions)
    return [*camera_actions, IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(moveit_path / "launch/simulation.launch.py")),
        launch_arguments={
            "scene": str(scene),
            "headless": LaunchConfiguration("headless"),
            "rviz": LaunchConfiguration("rviz"),
            "simulation_parameters": str(params),
            "urdf_extension": tool_urdf,
            "srdf_extension": tool_srdf,
            "servo_config": str(package / "config/servo.yaml") if LaunchConfiguration(
                "servo").perform(context) == "true" else "",
            "extra_controllers": "gripper_controller",
            "initial_keyframe": "observe",
        }.items(),
    ), Node(
        package="visual_grasping", executable="gripper_width", output="screen",
        parameters=[{
            "use_sim_time": True,
            "force_closure": LaunchConfiguration("force_closure").perform(context) == "true",
            "contact_force_n": float(LaunchConfiguration("contact_force_n").perform(context)),
            "contact_hold_s": float(LaunchConfiguration("contact_hold_s").perform(context)),
            "link_radius_m": float(tool.get("link_radius_m", 0)),
            "open_angle_rad": float(tool.get("open_angle_rad", 0)),
            "minimum_opening_m": float(tool["min_gap_m"]),
            "maximum_opening_m": float(tool["max_gap_m"]),
        }],
    )]


def generate_launch_description():
    """Launch the supplied scene with optional simulation and RViz windows."""
    return LaunchDescription([
        DeclareLaunchArgument("scene", default_value=str(TABLETOP_DIR / "scene.xml")),
        DeclareLaunchArgument("camera_model", default_value="auto", choices=list(CAMERA_MODELS)),
        DeclareLaunchArgument("camera_config", default_value="src/visual_grasping/config/gemini305.yaml"),
        DeclareLaunchArgument("servo", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("motion_tests", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("force_closure", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("contact_force_n", default_value="2.0"),
        DeclareLaunchArgument("contact_hold_s", default_value="0.06"),
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        OpaqueFunction(function=setup),
    ])
