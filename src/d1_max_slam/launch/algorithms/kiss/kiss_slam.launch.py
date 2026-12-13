"""Run upstream KISS-SLAM from the selected D1 Max point cloud."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Expose the algorithm settings, map publication period, and export directory."""
    return LaunchDescription([
        DeclareLaunchArgument("input_topic"),
        DeclareLaunchArgument("algorithm_config"),
        DeclareLaunchArgument("base_frame"),
        DeclareLaunchArgument("use_sim_time"),
        DeclareLaunchArgument("publish_odom_tf"),
        DeclareLaunchArgument("slam_output", default_value="results/d1_max_slam/kiss_slam"),
        DeclareLaunchArgument("map_publish_period_s", default_value="10.0"),
        DeclareLaunchArgument(
            "thin_horizontal_planes", default_value=LaunchConfiguration("simulated_scans", default="false"),
        ),
        Node(
            package="d1_max_slam", executable="kiss_slam", output="screen",
            remappings=[("scan", LaunchConfiguration("input_topic"))],
            parameters=[{
                "config_file": LaunchConfiguration("algorithm_config"),
                "base_frame": LaunchConfiguration("base_frame"),
                "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                "publish_odom_tf": ParameterValue(LaunchConfiguration("publish_odom_tf"), value_type=bool),
                "output_dir": LaunchConfiguration("slam_output"),
                "map_publish_period_s": ParameterValue(LaunchConfiguration("map_publish_period_s"), value_type=float),
                "thin_horizontal_planes": ParameterValue(
                    LaunchConfiguration("thin_horizontal_planes"), value_type=bool,
                ),
            }],
        ),
    ])
