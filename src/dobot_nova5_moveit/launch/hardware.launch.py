"""Run SDK ServoP or explicitly select the MoveIt ServoJ compatibility path."""

from ipaddress import IPv4Address
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, Shutdown
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
import yaml

from dobot_nova5_moveit.teleoperation import JOINTS
from dobot_nova5_moveit.teleoperation.dashboard import PERIODS
from dobot_nova5_moveit.teleoperation.guard import MAX_JOINT_SPEED, SERVO_INPUT_TIMEOUT
from dobot_nova5_moveit.teleoperation.launch_support import (
    default_urdf, gamepad_node, load_robot,
)
from dobot_nova5_moveit.teleoperation.payload import load_payload, session_profile
from dobot_nova5_moveit.teleoperation.singularity import condition_limits


def moveit_nodes(config):
    """Build the optional ServoJ graph only when explicitly requested."""
    robot = load_robot(default_urdf())
    semantics = ET.parse(config / "nova5_robot.srdf").getroot()
    limits = yaml.safe_load((config / "joint_limits.yaml").read_text(encoding="utf-8"))
    for name in JOINTS:
        limits["joint_limits"][name]["max_velocity"] = MAX_JOINT_SPEED
    servo = yaml.safe_load((config / "teleoperation/servo.yaml").read_text(encoding="utf-8"))
    thresholds = condition_limits(servo)
    servo.update(joint_topic="/nova5_feedback/joint_states",
                 command_out_topic="/nova5_hardware/candidate",
                 publish_period=PERIODS["servoj"],
                 incoming_command_timeout=SERVO_INPUT_TIMEOUT, check_collisions=True)
    description = {"robot_description": ET.tostring(robot, encoding="unicode")}
    params = {
        **description,
        "robot_description_semantic": ET.tostring(semantics, encoding="unicode"),
        "robot_description_kinematics": yaml.safe_load((config / "kinematics.yaml").read_text()),
        "robot_description_planning": limits, "moveit_servo": servo,
    }
    actions = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[description], remappings=[("joint_states", "/nova5_feedback/joint_states")],
             on_exit=Shutdown(reason="State publisher stopped.")),
        Node(package="moveit_servo", executable="servo_node_main", name="servo_node",
             parameters=[params], output="screen", on_exit=Shutdown(reason="MoveIt Servo stopped.")),
    ]
    return actions, thresholds


def setup(context):
    """Use only the measured state and keep Servo output off trajectory controller topics."""
    mode = LaunchConfiguration("mode").perform(context)
    backend = LaunchConfiguration("backend").perform(context)
    continuous = LaunchConfiguration("continuous_servop").perform(context)
    if continuous == "true" and backend != "servop":
        raise ValueError("Continuous ServoP requires backend:=servop.")
    gamepad = LaunchConfiguration("gamepad").perform(context) == "true"
    viewer = LaunchConfiguration("viewer").perform(context) == "true"
    if mode in ("live", "gripper") and not gamepad:
        raise ValueError("Live operation requires the Xbox driver.")
    root = Path.cwd()
    python = root / ".venv/bin/python"
    scene = root / "sim/robots/dobot_nova5/scene.xml"
    config = Path(get_package_share_directory("dobot_nova5_moveit")) / "config"
    settings = config / "teleoperation/xbox.yaml"
    port = LaunchConfiguration("gripper_port").perform(context)
    direction = LaunchConfiguration("gripper_open").perform(context)
    if mode == "gripper":
        # Keep arm commands and the gripper test mutually exclusive.
        if backend != "servop" or continuous == "true":
            raise ValueError("Gripper tests do not use a motion backend or continuous ServoP.")
        if not port.startswith("/dev/"):
            raise ValueError("Set gripper_port to the USB RS-485 device path.")
        return [
            ExecuteProcess(
                cmd=[str(python), "-m", "dobot_nova5_moveit.teleoperation.gripper_node",
                     str(settings), str(config.parent / "web/gripper.html"), port, direction,
                     "--motion", LaunchConfiguration("gripper_motion").perform(context),
                     "--speed", LaunchConfiguration("gripper_speed").perform(context),
                     *([] if viewer else ["--no-browser"])],
                output="screen", on_exit=Shutdown(reason="Gripper test ended.")),
            gamepad_node(yaml.safe_load(settings.read_text(encoding="utf-8"))),
        ]
    gripper_args = []
    if port:
        if not port.startswith("/dev/") or LaunchConfiguration("gripper_motion").perform(context) != "hold":
            raise ValueError("Linked operation requires a /dev/ serial port and hold mode.")
        if mode == "preview":
            direction = "observe"
        speed = LaunchConfiguration("gripper_speed").perform(context)
        gripper_args = ["-p", f"gripper_port:={port}", "-p", f"gripper_open:={direction}",
                        "-p", f"gripper_speed:={speed}"]
    elif direction != "observe":
        raise ValueError("Set gripper_port before selecting the open endpoint.")
    # Fail before starting the viewer or Xbox driver. The arm node rechecks the
    # file independently so direct invocations still enforce the same limits.
    live = mode == "live"
    profile = session_profile(LaunchConfiguration("payload_file").perform(context),
                              linked=bool(port), live=live)
    if profile:
        path = Path(profile).expanduser().resolve()
        try:
            load_payload(path, live)
        except (OSError, ValueError, yaml.YAMLError) as error:
            raise ValueError(f"Cannot use payload file {path}: {error}") from error
        gripper_args.extend(["-p", f"payload_file:={path}"])
    address = str(IPv4Address(LaunchConfiguration("robot_ip").perform(context)))
    actions, thresholds = moveit_nodes(config) if backend == "servoj" else ([], ())
    start_limit = thresholds[2] if thresholds else 0.
    viewer_args = ["--singularity-thresholds", *map(str, thresholds)] if thresholds else []
    actions.append(ExecuteProcess(
        cmd=[str(python), "-m", "dobot_nova5_moveit.teleoperation.hardware",
             mode, str(scene), str(settings), str(start_limit), backend,
             "--ros-args", "-p", f"robot_ip:={address}", "-p", f"continuous_servop:={continuous}", *gripper_args],
        output="screen", additional_env={"MUJOCO_GL": "glfw"},
        on_exit=Shutdown(reason="Hardware session ended.")))
    if viewer:
        actions.append(ExecuteProcess(
            cmd=[str(python), "-m", "dobot_nova5_moveit.teleoperation.viewer",
                 str(scene), "--hardware", mode, "--backend", backend, *viewer_args],
            additional_env={"MUJOCO_GL": "glfw"},
            output="screen", on_exit=Shutdown(reason="Hardware window closed.")))
    if gamepad:
        actions.append(gamepad_node(yaml.safe_load(settings.read_text(encoding="utf-8"))))
    return actions


def generate_launch_description():
    """Default to checking hardware targets without opening a dashboard socket."""
    return LaunchDescription([
        DeclareLaunchArgument("robot_ip", default_value="", description="Required for arm modes"),
        DeclareLaunchArgument("payload_file", default_value="", description="Tool YAML override. Linked sessions default to ~/.config/dobot_nova5/ctag2f120d_418_01.yaml"),
        DeclareLaunchArgument("gripper_port", default_value="", description="USB RS-485 device path"),
        DeclareLaunchArgument("gripper_motion", default_value="hold", choices=["hold", "once"],
                              description="Hold to move, or continue to the endpoint after release."),
        DeclareLaunchArgument("gripper_speed", default_value="10", choices=["10", "50"],
                              description="Endpoint speed in percent: initial test or vendor sample."),
        DeclareLaunchArgument("gripper_open", default_value="observe", choices=["observe", "min", "max"],
                              description="Verified open endpoint, or read-only observation."),
        DeclareLaunchArgument("mode", default_value="preview", choices=["preview", "live", "gripper"]),
        DeclareLaunchArgument("backend", default_value="servop", choices=list(PERIODS),
                              description="Dobot V4 tool poses (servop) or MoveIt joint targets (servoj)"),
        DeclareLaunchArgument(
            "continuous_servop", choices=["true", "false"],
            default_value=PythonExpression([
                "'true' if '", LaunchConfiguration("backend"), "' == 'servop' and '",
                LaunchConfiguration("mode"), "' != 'gripper' else 'false'",
            ]),
            description="Hold the last ServoP target while centered with LB down (default for ServoP)."),
        DeclareLaunchArgument("gamepad", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("viewer", default_value="true", choices=["true", "false"],
                              description="Open the MuJoCo window or the gripper test page."),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        OpaqueFunction(function=setup),
    ])
