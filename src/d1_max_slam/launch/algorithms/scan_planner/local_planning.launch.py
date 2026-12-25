"""Launch SCAN using the variant selected by the local planning experiment."""

from d1_max_slam.algorithms.scan_planner.launch import planner_launch


def generate_launch_description():
    """Start the shared bridge with the selected algorithm's configuration."""
    return planner_launch()
