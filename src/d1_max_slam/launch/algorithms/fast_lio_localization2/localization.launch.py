"""Launch fast_lio_localization2 with the shared D1 Max prior-map interface."""

from d1_max_slam.algorithms.fast_lio_localization.launch import description


def generate_launch_description():
    """Select the upstream implementation for this experiment."""
    return description("fast_lio_localization2")
