"""Launch the standalone D1 Max motor simulation from a ROS 2 terminal."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    """Run the viewer in the project environment and exit when its window closes."""
    root = Path(__file__).resolve().parents[3]
    python = root / ".venv/bin/python"
    script = root / "scripts/rl_locomotion/manual_drive.py"
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "python",
                default_value=str(python),
                description="Python with the manual drive dependencies (default: project .venv).",
            ),
            DeclareLaunchArgument(
                "profile", default_value="original",
                description="Whole-body profile accepted by manual_drive.py --profile.",
            ),
            ExecuteProcess(
                cmd=[LaunchConfiguration("python"), "-u", str(script),
                     "--profile", LaunchConfiguration("profile")],
                cwd=str(root),
                name="d1_manual_drive",
                output="screen",
                # Keep ROS package overlays out of the standalone viewer.
                additional_env={"PYTHONPATH": "", "MUJOCO_GL": "glfw"},
                on_exit=[Shutdown(reason="Manual drive viewer closed")],
            ),
        ]
    )
