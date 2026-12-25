"""Launch MoveIt and the Nova 5 trajectory controller against MuJoCo."""

import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from dobot_nova5_moveit.teleoperation.launch_support import default_urdf, load_robot

PACKAGE = "dobot_nova5_moveit"
CONTROLLER = "nova5_group_controller"
JOINTS = tuple(f"joint{index}" for index in range(1, 7))


def plugin_environment(context, package, library):
    """Keep a Humble plugin mapped until its owning simulation process exits.

    Callback groups release weak references after pluginlib unloads the code
    that owns their control blocks. Scope the extra reference to this node
    and preserve any libraries already requested by the launching environment.
    """
    env = context.environment
    if sys.platform != "linux" or env.get("ROS_DISTRO") != "humble":
        return {}
    path = Path(get_package_prefix(package)) / "lib" / library
    if not path.is_file():
        return {}
    existing = env.get("LD_PRELOAD", "")
    if str(path) in existing.replace(":", " ").split():
        return {}
    return {"LD_PRELOAD": f"{existing}:{path}" if existing else str(path)}


def make_robot_description(urdf, scene, headless, extension="", initial_keyframe=""):
    """Add simulated hardware and resolve mesh URIs in the Dobot URDF.

    Args:
        urdf: Path to nova5_robot.urdf in the Dobot description tree.
        scene: Path to the fixed-base MuJoCo scene XML.
        headless: Boolean string consumed by the MuJoCo hardware plugin.
        extension: Optional XML containing application-specific URDF and control joints.
        initial_keyframe: Optional MuJoCo keyframe name.

    Returns:
        URDF XML with the position command and joint state interfaces.

    Raises:
        FileNotFoundError: If the URDF, scene, or a Dobot mesh is missing.
    """
    if not scene.is_file():
        raise FileNotFoundError(f"MuJoCo scene not found: {scene}. Set the scene argument.")

    robot = load_robot(urdf)

    control = ET.SubElement(robot, "ros2_control", name="Nova5MuJoCo", type="system")
    hardware = ET.SubElement(control, "hardware")
    plugin = ET.SubElement(hardware, "plugin")
    plugin.text = "mujoco_ros2_control/MujocoSystemInterface"
    ET.SubElement(hardware, "param", name="mujoco_model").text = str(scene)
    ET.SubElement(hardware, "param", name="headless").text = headless
    if initial_keyframe:
        ET.SubElement(hardware, "param", name="initial_keyframe").text = initial_keyframe
    for name in JOINTS:
        joint = ET.SubElement(control, "joint", name=name)
        ET.SubElement(joint, "command_interface", name="position")
        ET.SubElement(joint, "state_interface", name="position")
        ET.SubElement(joint, "state_interface", name="velocity")
    if extension:
        tool = ET.fromstring(extension)
        for element in tool:
            if element.tag == "ros2_control":
                control.extend(element)
            else:
                robot.append(element)
    return ET.tostring(robot, encoding="unicode")


def launch_setup(context):
    """Resolve launch arguments and assemble the simulation and planning nodes.

    Args:
        context: Active ROS launch context with the resolved path and UI options.

    Returns:
        Launch actions for the simulator, controllers, MoveIt and optional RViz.
    """
    config = Path(get_package_share_directory(PACKAGE)) / "config"
    urdf = Path(LaunchConfiguration("urdf").perform(context)).expanduser().resolve()
    scene = Path(LaunchConfiguration("scene").perform(context)).expanduser().resolve()
    headless = LaunchConfiguration("headless").perform(context).lower()
    if headless not in ("true", "false"):
        raise ValueError("headless must be 'true' or 'false'.")

    extension = LaunchConfiguration("urdf_extension").perform(context)
    keyframe = LaunchConfiguration("initial_keyframe").perform(context)
    semantics = ET.parse(config / "nova5_robot.srdf").getroot()
    extra_semantics = LaunchConfiguration("srdf_extension").perform(context)
    if extra_semantics:
        semantics.extend(ET.fromstring(extra_semantics))
    robot_description = {"robot_description": make_robot_description(
        urdf, scene, headless, extension, keyframe
    )}
    sim_time = {"use_sim_time": True}
    moveit_config = {
        **robot_description,
        "robot_description_semantic": ET.tostring(semantics, encoding="unicode"),
        "robot_description_kinematics": yaml.safe_load(
            (config / "kinematics.yaml").read_text(encoding="utf-8")
        ),
        "robot_description_planning": yaml.safe_load(
            (config / "joint_limits.yaml").read_text(encoding="utf-8")
        ),
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": yaml.safe_load((config / "ompl_planning.yaml").read_text(encoding="utf-8")),
    }
    cap = LaunchConfiguration("joint_speed_cap").perform(context)
    if cap:
        speed = float(cap)
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError("joint_speed_cap must be a positive speed in rad/s.")
        limits = moveit_config["robot_description_planning"]["joint_limits"]
        for name in JOINTS:
            limits[name]["max_velocity"] = min(speed, limits[name]["max_velocity"])
    moveit_controllers = yaml.safe_load(
        (config / "moveit_controllers.yaml").read_text(encoding="utf-8")
    )
    parameters = [str(config / "ros2_controllers.yaml"), sim_time]
    simulation_env = {}
    extra_parameters = LaunchConfiguration("simulation_parameters").perform(context)
    if extra_parameters:
        parameters.append(extra_parameters)
        # The bare arm and gamepad scenes do not need the camera plugin library.
        settings = yaml.safe_load(Path(extra_parameters).read_text(encoding="utf-8"))
        plugins = settings.get("/**", {}).get("ros__parameters", {}).get("mujoco_plugins", {})
        if any(item.get("type", "").startswith("mujoco_ros2_control_plugins/") for item in plugins.values()):
            simulation_env = plugin_environment(
                context, "mujoco_ros2_control_plugins", "libmujoco_ros2_control_plugins_impl.so"
            )
    planning_env = {}
    move_group = IfCondition(LaunchConfiguration("move_group"))
    if move_group.evaluate(context):
        planning_env = plugin_environment(
            context, "moveit_simple_controller_manager", "libmoveit_simple_controller_manager.so"
        )
    controllers = ["joint_state_broadcaster", CONTROLLER]
    controllers.extend(LaunchConfiguration("extra_controllers").perform(context).split())

    optional_nodes = []
    servo_config = LaunchConfiguration("servo_config").perform(context)
    if servo_config:
        # Share move_group's exact robot model, limits and tool extensions.
        servo = yaml.safe_load(Path(servo_config).read_text(encoding="utf-8"))
        optional_nodes.append(Node(
            package="moveit_servo", executable="servo_node_main", name="servo_node",
            parameters=[moveit_config, {"moveit_servo": servo}, sim_time],
            output="screen",
        ))

    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[robot_description, sim_time],
            output="screen",
        ),
        Node(
            package="mujoco_ros2_control",
            executable="ros2_control_node",
            additional_env=simulation_env,
            parameters=parameters,
            remappings=[("~/robot_description", "/robot_description")],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                *controllers,
                "--controller-manager", "/controller_manager",
                "--controller-manager-timeout", "30",
            ],
            output="screen",
        ),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            condition=move_group,
            additional_env=planning_env,
            parameters=[moveit_config, moveit_controllers, sim_time],
            output="screen",
        ),
        *optional_nodes,
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", LaunchConfiguration("rviz_config", default=str(config / "moveit.rviz"))],
            parameters=[moveit_config, sim_time],
            condition=IfCondition(LaunchConfiguration("rviz")),
            output="screen",
        ),
    ]


def generate_launch_description():
    """Declare inputs for the Nova 5 planning and execution launch."""
    repo = Path.cwd()
    urdf = default_urdf()
    return LaunchDescription([
        DeclareLaunchArgument("urdf", default_value=str(urdf), description="Dobot URDF path"),
        DeclareLaunchArgument(
            "scene",
            default_value=str(repo / "sim" / "robots" / "dobot_nova5" / "scene.xml"),
            description="Fixed-base Nova 5 MuJoCo scene path",
        ),
        DeclareLaunchArgument("headless", default_value="true", description="Hide the MuJoCo UI"),
        DeclareLaunchArgument("rviz", default_value="false", description="Start RViz with MoveIt"),
        DeclareLaunchArgument("move_group", default_value="true",
                              description="Start move_group for planning requests"),
        DeclareLaunchArgument("urdf_extension", default_value=""),
        DeclareLaunchArgument("srdf_extension", default_value=""),
        DeclareLaunchArgument("servo_config", default_value="", description="Optional MoveIt Servo YAML"),
        DeclareLaunchArgument("simulation_parameters", default_value=""),
        DeclareLaunchArgument("extra_controllers", default_value=""),
        DeclareLaunchArgument("initial_keyframe", default_value=""),
        DeclareLaunchArgument("joint_speed_cap", default_value="",
                              description="Optional stricter arm velocity limit in rad/s"),
        OpaqueFunction(function=launch_setup),
    ])
