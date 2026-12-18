"""Shared bare-arm assets and Xbox driver for simulation and hardware launches."""

import os
from pathlib import Path
import xml.etree.ElementTree as ET

from launch.actions import Shutdown
from launch_ros.actions import Node

DOBOT_REVISION = "7807ef8fb31e8f86a76cd474a4a9cddffef6eca9"
DOBOT_MESH_PREFIX = "package://dobot_rviz/"

# Model the floor in Servo's fixed workcell so it needs no external scene publisher.
FLOOR = """
<robot>
  <link name="simulation_floor">
    <collision>
      <origin xyz="0 0 -0.02"/>
      <geometry><box size="4 4 0.04"/></geometry>
    </collision>
  </link>
  <joint name="floor_mount" type="fixed">
    <parent link="dummy_link"/>
    <child link="simulation_floor"/>
  </joint>
</robot>
"""
BASE_CONTACT = """
<robot>
  <disable_collisions link1="base_link" link2="simulation_floor" reason="Adjacent"/>
</robot>
"""


def default_urdf():
    """Locate the pinned Nova 5 URDF in the shared asset cache."""
    workspace = Path(os.environ.get("SHARED_ROOT") or Path.cwd().parent).expanduser()
    urdf = (
        workspace / ".cache" / "robot_assets" / "dobot_nova5" / DOBOT_REVISION
        / "dobot_rviz" / "urdf" / "nova5_robot.urdf"
    )
    return urdf


def load_robot(urdf):
    """Resolve visual and collision meshes without adding any hardware plugin."""
    if not urdf.is_file():
        raise FileNotFoundError(
            f"Dobot URDF not found: {urdf}. "
            "Run python3 scripts/dobot_nova5/download_description.py or set urdf."
        )
    robot = ET.parse(urdf).getroot()
    for mesh in robot.iter("mesh"):
        filename = mesh.attrib["filename"]
        if filename.startswith(DOBOT_MESH_PREFIX):
            mesh_path = urdf.parent.parent / filename.removeprefix(DOBOT_MESH_PREFIX)
            if not mesh_path.is_file():
                raise FileNotFoundError(f"Dobot mesh not found: {mesh_path}")
            mesh.set("filename", mesh_path.as_uri())

    return robot


def gamepad_node(settings):
    """Use the same Bluetooth mapping and driver watchdog in both control modes."""
    return Node(
        package="joy", executable="game_controller_node", output="screen",
        parameters=[{"device_name": settings["device_name"], "deadzone": 0.0,
                     "autorepeat_rate": 50.0, "sticky_buttons": False}],
        additional_env={"SDL_GAMECONTROLLERCONFIG": settings["sdl_mapping"],
                        "SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS": "1"},
        remappings=[("joy", "/nova5_teleop/joy")],
        on_exit=Shutdown(reason="Gamepad driver stopped."),
    )
