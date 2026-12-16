"""Launch the D1 Max SLAM sensor simulation."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Launch dual Airy scans and reference poses using repository-relative defaults."""
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="sim/robots/d1_max/scene.xml"),
        DeclareLaunchArgument("lidar_config", default_value="sim/robots/d1_max/d1_max_lidar.yaml"),
        DeclareLaunchArgument("scene_config", default_value="sim/scenes/d1_max_slam/config.yaml"),
        DeclareLaunchArgument("acquisition_profile", default_value="default"),
        Node(
            package="d1_max_slam", executable="simulation", output="screen",
            arguments=[
                "--acquisition-profile", LaunchConfiguration("acquisition_profile"),
                "--model", LaunchConfiguration("model"),
                "--lidar-config", LaunchConfiguration("lidar_config"),
                "--scene-config", LaunchConfiguration("scene_config"),
            ],
        ),
    ])
