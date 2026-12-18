"""Launch a local MuJoCo simulation, MoveIt Servo and a Link6 joystick controller."""

import math
from pathlib import Path
from tempfile import NamedTemporaryFile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable, Shutdown,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from dobot_nova5_moveit.teleoperation.launch_support import BASE_CONTACT, FLOOR, gamepad_node

PACKAGE = "dobot_nova5_moveit"


def make_scene(directory, joints):
    """Expand the stock MJCF include and add a teleoperation-only reset key."""
    scene = ET.parse(directory / "scene.xml").getroot()
    include = scene.find("include")
    robot = ET.parse(directory / include.get("file")).getroot()
    compiler = robot.find("compiler")
    compiler.set("meshdir", str((directory / compiler.get("meshdir")).resolve()))
    scene.remove(include)
    scene[:0] = list(robot)
    if len(joints) != 6:
        raise ValueError("The simulated start pose requires six joint angles.")
    # Match the arm and lighter wrist response to 25 ms Servo increments.
    # These kv/kp ratios are tuned for the bare simulation, with torque limits intact.
    lag = {"joint4": 0.0223, "joint5": 0.021, "joint6": 0.021}
    for actuator in scene.findall("actuator/position"):
        name = actuator.get("joint")
        angle = joints[int(name.removeprefix("joint")) - 1]
        lower, upper = map(float, actuator.get("ctrlrange").split())
        if not math.isfinite(angle) or not lower <= angle <= upper:
            raise ValueError(f"Invalid start position for {name}.")
        damping = float(actuator.get("kv")) * 5
        actuator.set("kv", str(damping))
        actuator.set("kp", str(damping / lag.get(name, 0.020)))
    angles = " ".join(str(x) for x in joints)
    ET.SubElement(scene.find("keyframe"), "key", name="teleop", qpos=angles, ctrl=angles)
    with NamedTemporaryFile(prefix="nova5-teleop-", suffix=".xml", delete=False) as file:
        ET.ElementTree(scene).write(file, encoding="utf-8")
        return Path(file.name)


def setup(context):
    """Start a single simulation with optional interactive display and physical gamepad."""
    root = Path.cwd()
    package = Path(get_package_share_directory(PACKAGE))
    config = package / "config/teleoperation"
    path = Path(LaunchConfiguration("config").perform(context)).resolve()
    settings = yaml.safe_load(path.read_text(encoding="utf-8"))
    viewer = LaunchConfiguration("viewer").perform(context) == "true"
    gamepad = LaunchConfiguration("gamepad").perform(context) == "true"
    python = root / ".venv/bin/python"
    if viewer and not python.is_file():
        raise FileNotFoundError("Prepare the project venv for the viewer. See docs/setup.md.")
    robot = root / "sim/robots/dobot_nova5"
    scene = make_scene(robot, settings["start_joints_rad"])

    def cleanup(context):
        """Remove only this launch's generated MJCF file."""
        scene.unlink(missing_ok=True)

    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(package / "launch/simulation.launch.py")),
            launch_arguments={
                "scene": str(scene), "headless": "true", "rviz": "false",
                "servo_config": str(config / "servo.yaml"),
                "initial_keyframe": "teleop", "move_group": "false",
                "urdf_extension": FLOOR, "srdf_extension": BASE_CONTACT,
                "simulation_parameters": str(config / "controllers.yaml"),
                "joint_speed_cap": "1.7453292519943295",
            }.items(),
        ),
        Node(package=PACKAGE, executable="xbox_teleop", output="screen",
             parameters=[{"config": str(path), "use_sim_time": True, "require_viewer": viewer}],
             on_exit=Shutdown(reason="Teleoperation stopped.")),
    ]
    if gamepad:
        actions.append(gamepad_node(settings))
    if viewer:
        # Use the venv for rendering only. ros2_control owns all physics and simulation time.
        actions.append(ExecuteProcess(
            cmd=[str(python), "-m", "dobot_nova5_moveit.teleoperation.viewer",
                 str(robot / "scene.xml")],
            additional_env={"MUJOCO_GL": "glfw"}, output="screen",
            on_exit=Shutdown(reason="Teleoperation window closed."),
        ))
    return actions


def generate_launch_description():
    """Declare the fixed-base simulator and the input/display switches for testing."""
    path = Path(get_package_share_directory(PACKAGE)) / "config/teleoperation/xbox.yaml"
    return LaunchDescription([
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        DeclareLaunchArgument("config", default_value=str(path)),
        DeclareLaunchArgument("gamepad", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("viewer", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=setup),
    ])
