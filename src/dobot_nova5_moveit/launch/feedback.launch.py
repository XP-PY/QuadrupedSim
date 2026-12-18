"""Launch the receive-only bridge and optional gamepad-operated MuJoCo display."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from dobot_nova5_moveit.teleoperation.launch_support import gamepad_node


def view_input(context):
    """Add display shortcuts without creating any control node or command socket."""
    if not all(IfCondition(LaunchConfiguration(key)).evaluate(context) for key in ("viewer", "gamepad")):
        return []
    package = Path(get_package_share_directory("dobot_nova5_moveit"))
    settings = package / "config/teleoperation/xbox.yaml"
    return [gamepad_node(yaml.safe_load(settings.read_text(encoding="utf-8")))]


def generate_launch_description():
    """Isolate physical feedback from the joystick, Servo and trajectory controllers."""
    root = Path.cwd()
    return LaunchDescription([
        DeclareLaunchArgument("robot_ip", description="IPv4 address of the Nova 5 controller"),
        DeclareLaunchArgument("viewer", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("gamepad", default_value="true", choices=["true", "false"]),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        Node(package="dobot_nova5_moveit", executable="nova5_feedback", output="screen",
             parameters=[{"robot_ip": LaunchConfiguration("robot_ip")}],
             on_exit=Shutdown(reason="Feedback receiver stopped.")),
        ExecuteProcess(
            cmd=[str(root / ".venv/bin/python"), "-m", "dobot_nova5_moveit.teleoperation.viewer",
                 str(root / "sim/robots/dobot_nova5/scene.xml"), "--feedback"],
            additional_env={"MUJOCO_GL": "glfw"}, output="screen",
            condition=IfCondition(LaunchConfiguration("viewer")),
            on_exit=Shutdown(reason="Read-only display closed."),
        ),
        OpaqueFunction(function=view_input),
    ])
