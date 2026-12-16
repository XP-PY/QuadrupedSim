"""Launch the standalone D1 Max motor simulation from a ROS 2 terminal."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    """Run the viewer in its own Python environment and exit when its window closes."""
    root = Path(__file__).resolve().parents[3]
    python = root.parent / ".cache/quadrupedsim/rl_locomotion/venv/bin/python"
    script = root / "scripts/rl_locomotion/manual_drive.py"
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "python",
                default_value=str(python),
                description="Python with the RL replay dependencies.",
            ),
            ExecuteProcess(
                cmd=[LaunchConfiguration("python"), "-u", str(script)],
                cwd=str(root),
                name="d1_manual_drive",
                output="screen",
                # The ROS distro may use a different Python ABI from Sim2Motor.
                additional_env={"PYTHONPATH": "", "MUJOCO_GL": "glfw"},
                on_exit=[Shutdown(reason="Manual drive viewer closed")],
            ),
        ]
    )
