"""Connect the upstream KISS-ICP ROS 2 node to a D1 Max point cloud."""

from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Run the upstream launch with D1 Max input and odometry frame settings."""
    try:
        upstream = Path(get_package_share_directory("kiss_icp")) / "launch/odometry.launch.py"
    except PackageNotFoundError as error:
        raise RuntimeError(
            "Install KISS-ICP and source its ROS 2 workspace before running this experiment."
        ) from error

    return LaunchDescription([
        DeclareLaunchArgument("input_topic"),
        DeclareLaunchArgument("algorithm_config"),
        DeclareLaunchArgument("base_frame"),
        DeclareLaunchArgument("use_sim_time"),
        DeclareLaunchArgument("publish_odom_tf"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(upstream)),
            launch_arguments={
                "topic": LaunchConfiguration("input_topic"),
                "config_file": LaunchConfiguration("algorithm_config"),
                "base_frame": LaunchConfiguration("base_frame"),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "publish_odom_tf": LaunchConfiguration("publish_odom_tf"),
                "lidar_odom_frame": "odom_lidar",
                "invert_odom_tf": "false",
                "visualize": "false",
            }.items(),
        ),
    ])
