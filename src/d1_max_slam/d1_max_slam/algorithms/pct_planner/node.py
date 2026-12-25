#!/usr/bin/env python3
"""Run a single native PCT worker behind the shared ROS planning bridge."""

from concurrent.futures import ProcessPoolExecutor
import multiprocessing
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
import yaml

from d1_max_slam.algorithms.pct_planner import backend
from d1_max_slam.algorithms.pct_planner_original import backend as original
from d1_max_slam.global_planning import planning_config
from d1_max_slam.global_planning_ros import PlanningBridge


class PlannerNode(Node):
    """Handle ROS callbacks independently of the upstream pybind11 planner."""

    def __init__(self, pool):
        """Validate one map and parameter set for the lifetime of this node."""
        super().__init__("pct_planner_adapter")
        experiment = Path(self.declare_parameter("experiment_config", "").value)
        profile = yaml.safe_load(experiment.read_text(encoding="utf-8"))
        variants = {"pct_planner": (backend, "limx"), "pct_planner_original": (original, "byangw")}
        if profile.get("algorithm") not in variants:
            raise ValueError("Expected pct_planner or pct_planner_original.")
        implementation, source = variants[profile["algorithm"]]
        self.run_query = implementation.run_query
        config = planning_config(profile, experiment, self.declare_parameter("map_path", "").value)
        if config.map_path.suffix != ".pickle":
            raise ValueError("PCT requires a trusted .pickle tomogram. Run build_pct_map.sh first.")
        self.map_path = config.map_path
        self.root = self.declare_parameter("pct_root", "").value
        self.settings = self.declare_parameter("algorithm_config", "").value
        if Path(self.root).name != source:
            raise ValueError("PCT launch and algorithm variants must match.")
        implementation.load_settings(self.settings)
        self.pool = pool
        self.active = None
        self.bridge = PlanningBridge(self, config, self.submit)
        self.create_timer(0.05, self.collect)

    def submit(self, request):
        """Queue a new request, abandoning any previous or superseded future."""
        if self.active is not None:
            self.active[1].cancel()
        future = self.pool.submit(self.run_query, self.root, self.map_path, self.settings, request)
        self.active = request, future

    def collect(self):
        """Return the latest completed result from the ROS callback group."""
        if self.active is None or not self.active[1].done():
            return
        request, future = self.active
        self.active = None
        try:
            path = future.result()
        except Exception as error:
            self.bridge.fail(request, str(error))
            return
        self.bridge.finish(request, path)


def main():
    """Spin the adapter and release both ROS and the worker on shutdown."""
    rclpy.init()
    node = None
    try:
        # Spawn avoids forking a running DDS participant. Native planning may
        # hold the GIL, so a thread would block pose expiry and new goals.
        with ProcessPoolExecutor(max_workers=1, mp_context=multiprocessing.get_context("spawn")) as pool:
            node = PlannerNode(pool)
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
