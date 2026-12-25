"""Start the byangw PCT adapter in a dedicated ROS process."""

from d1_max_slam.algorithms.pct_planner.launch import planner_launch


def generate_launch_description():
    """Select the matching native installation."""
    return planner_launch("byangw")
