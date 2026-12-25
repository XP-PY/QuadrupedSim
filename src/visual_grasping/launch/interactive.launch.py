"""Start the selected models, one ROS simulation and its interactive controls."""

import os
from pathlib import Path
import subprocess
from tempfile import NamedTemporaryFile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler, Shutdown,
)
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from visual_grasping.configuration import (
    CAMERA_MODELS, SERVO_STRATEGIES, force_closure, load_interactive, resolve_camera_model,
)
from visual_grasping.interactive.inference import endpoints, healthy, listening
from visual_grasping.simulation import tool_dimensions


def prepare_scene(scene):
    """Generate a missing stock layout with the separate MuJoCo interpreter."""
    if scene.is_file():
        return
    python = Path(".venv/bin/python")
    if not python.is_file():
        raise RuntimeError(f"Missing {scene}. Build the tabletop scene before launching.")
    layout = "box" if scene.stem == "scene" else scene.stem
    environment = os.environ.copy()
    environment.pop("PYTHONPATH", None)
    if layout == "tracking_ycb":
        prepare_scene(scene.with_name("multi_object.xml"))
        command = [str(python), "scripts/visual_grasping/build_tracking_scene.py"]
    else:
        command = [str(python), "scripts/nova5_tabletop/build_scene.py", "--target", layout]
    subprocess.run(command, check=True, env=environment)


def rviz_layout(path, options, frame, camera_model):
    """Write a per-session RViz configuration without changing the installed template."""
    layout = yaml.safe_load(path.read_text(encoding="utf-8"))
    manager = layout["Visualization Manager"]
    manager["Global Options"]["Fixed Frame"] = frame
    for item in manager["Displays"]:
        if item.get("Option") == "depth" and camera_model == "gemini305":
            item.update({"Name": "Depth (mm)", "Min Value": 40.0, "Max Value": 600.0})
    manager["Displays"] = [
        item for item in manager["Displays"] if options.get(item.pop("Option", ""), True)
    ]
    if options["tile_windows"] and options["mujoco"]:
        try:
            from visual_grasping.interactive.keyboard import display, panel_geometry
            desktop = display.Display()
            geometry = panel_geometry(desktop.screen(), right=True)
            desktop.close()
            layout["Window Geometry"].update({k.capitalize(): v for k, v in geometry.items()})
        except ImportError:
            pass
    with NamedTemporaryFile(mode="w", prefix="visual-grasp-", suffix=".rviz", delete=False) as stream:
        yaml.safe_dump(layout, stream, sort_keys=False)
    return Path(stream.name)


def setup(context):
    """Launch model servers only when their ports are not already in use."""
    path = Path(LaunchConfiguration("config").perform(context)).expanduser().resolve()
    overrides = {key: LaunchConfiguration(key).perform(context) for key in ("route", "scene_key", "strategy")}
    settings = load_interactive(path, route=overrides["route"], scene=overrides["scene_key"],
                                strategy=overrides["strategy"])
    evaluation = LaunchConfiguration("evaluation").perform(context).lower() == "true"
    options = settings["visualization"]
    if evaluation:
        options.update(mujoco=False, rviz=False)
    if (options["mujoco"] or options["rviz"]) and not os.environ.get("DISPLAY"):
        raise RuntimeError("Set DISPLAY to a desktop session or turn both GUI windows off.")
    prepare_scene(settings["scene"])
    camera_model = resolve_camera_model(
        ET.parse(settings["scene"]).getroot(),
        LaunchConfiguration("camera_model").perform(context) or settings.get("camera_model", "auto"),
    )
    package = Path(get_package_share_directory("visual_grasping"))
    pipeline = settings["pipeline"]
    actions = [LogInfo(msg=(
        f"{settings['scene'].stem} | {camera_model} | {pipeline['target_selector']} | "
        f"{pipeline['grasp_generator']} | {pipeline['target_tracker']} | {pipeline['control_strategy']}"
    ))]
    for name, port in endpoints(settings["pipeline"]).items():
        if listening(port):
            if not healthy(name, port, 3000):
                raise RuntimeError(f"Port {port} is occupied but did not respond as {name}.")
            actions.append(LogInfo(msg=f"Reusing {name} on port {port}."))
        else:
            environment = {f"{name.upper()}_PORT": str(port)}
            if name == "anygrasp":
                # The SDK fixes the gripper dimensions when it loads the detector.
                tool = tool_dimensions(ET.parse(settings["scene"]).getroot())
                environment["ANYGRASP_MAX_WIDTH_M"] = str(tool["max_gap_m"])
                environment["ANYGRASP_FINGER_SPAN_M"] = str(tool["finger_span_m"])
            actions.append(ExecuteProcess(
                cmd=["bash", f"scripts/visual_grasping/serve_{name}.sh"],
                additional_env=environment,
                name=name, output="screen", on_exit=Shutdown(reason=f"{name} exited."),
            ))

    def start_manager(event, context):
        """Use the controller process ID to bind only this simulation's window."""
        if not evaluation and Path(event.cmd[0]).name == "ros2_control_node":
            return [Node(
                package="visual_grasping", executable="task_manager", output="screen",
                arguments=[str(path), str(event.pid), f"--camera-model={camera_model}", *[
                    f"--{key}={value}" for key, value in overrides.items() if value
                ]],
                on_exit=Shutdown(reason="The interactive task manager exited."),
            )]

    def stop_with_simulator(event, context):
        """Close the session when its simulation process exits."""
        if not context.is_shutdown and Path(event.cmd[0]).name == "ros2_control_node":
            return [Shutdown(reason="The MuJoCo simulator exited.")]

    actions.extend([
        RegisterEventHandler(OnProcessStart(on_start=start_manager)),
        RegisterEventHandler(OnProcessExit(on_exit=stop_with_simulator)),
    ])
    arguments = {
        "scene": str(settings["scene"]), "headless": str(not options["mujoco"]).lower(),
        "servo": str(pipeline["control_strategy"] in SERVO_STRATEGIES).lower(),
        "rviz": str(options["rviz"]).lower(),
        "camera_model": camera_model,
        "motion_tests": LaunchConfiguration("motion_tests"),
        "force_closure": str(force_closure(pipeline)).lower(),
        "contact_force_n": str(pipeline.get("ik_interp_mpc", {}).get("contact_force_n", 2.)),
        "contact_hold_s": str(pipeline.get("ik_interp_mpc", {}).get("contact_hold_s", .06)),
    }
    if options["rviz"]:
        layout = rviz_layout(package / "config/visual_grasping.rviz", options,
                             settings["pipeline"]["planning_frame"], camera_model)
        arguments["rviz_config"] = str(layout)

        def cleanup(context):
            """Remove the private display configuration after this session ends."""
            layout.unlink(missing_ok=True)

        actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(package / "launch/tabletop.launch.py")),
        launch_arguments=arguments.items(),
    ))
    return actions


def generate_launch_description():
    """Accept a session YAML from the repository or an external experiment."""
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="src/visual_grasping/config/interactive.yaml"),
        DeclareLaunchArgument("route", default_value=""),
        DeclareLaunchArgument("scene_key", default_value=""),
        DeclareLaunchArgument("camera_model", default_value="", choices=["", *CAMERA_MODELS]),
        DeclareLaunchArgument("strategy", default_value=""),
        DeclareLaunchArgument("evaluation", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("motion_tests", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=setup),
    ])
