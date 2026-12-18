#!/usr/bin/env python3
"""Run one tabletop operation at a time from scoped keys or ROS services."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from functools import partial
import json
from pathlib import Path
import time
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger

from visual_grasping.configuration import load_interactive
from visual_grasping.interactive.inference import pending_service
from visual_grasping.interactive.visualization import Visualization
from visual_grasping.interfaces import TargetQuery
from visual_grasping.pick_place import run, static_geometry
from visual_grasping.planning_execution.planner import MoveItPlanner
from visual_grasping.simulation import WorldReset, tool_dimensions


class TaskManager:
    """Serialize preview, motion and reset while keeping the control services responsive."""

    def __init__(self, node, settings, pid):
        """Start the readiness checks and register the configured input sources."""
        self.node = node
        self.settings = settings
        self.pipeline = settings["pipeline"]
        self.scene = ET.parse(settings["scene"]).getroot()
        self.tool = tool_dimensions(self.scene)
        self.view = Visualization(node, settings, self.tool)
        self.index = 0
        self.keyboard = None
        self.ready = False
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.job = None
        self.state = ""
        if settings["visualization"]["mujoco"]:
            try:
                from visual_grasping.interactive.keyboard import WindowKeys
                visual = settings["visualization"]
                self.keyboard = WindowKeys(pid, visual["tile_windows"] and visual["rviz"])
            except Exception as error:
                node.get_logger().warning(f"Window shortcuts unavailable. Use ROS services. {error}")
        for command in ("preview", "grasp", "next", "reset"):
            node.create_service(Trigger, f"/visual_grasping/{command}",
                                partial(self._service, command))
        self._status("starting")
        node.create_timer(0.05, self._poll)
        self.startup = node.create_timer(0.75, self._check_ready)

    @property
    def target(self):
        """Return the active target, which remains fixed during each operation."""
        return self.settings["targets"][self.index]

    def _status(self, stage):
        """Publish a short status and echo changes to the launch terminal."""
        text = f"{self.target['name']} | {stage}"
        if text != self.state:
            self.state = text
            self.view.status(text)
            self.node.get_logger().info(text)

    def _check_ready(self):
        """Enable commands once the controller actions and model services are available."""
        pending = pending_service(self.node, self.pipeline)
        if pending:
            self._status(f"waiting for {pending}")
            return
        self.ready = True
        self.startup.cancel()
        self._status("ready")
        self.node.get_logger().info(
            "Ctrl+P preview | Ctrl+G grasp | Ctrl+N next target | Ctrl+R reset | Ctrl+C quit in terminal"
        )

    def _service(self, command, request, response):
        """Acknowledge command acceptance immediately, before motion begins."""
        response.success, response.message = self.command(command)
        return response

    def command(self, command):
        """Reject overlapping requests instead of queuing unexpected motions."""
        if not self.ready or self.job is not None:
            return False, f"Unavailable: {self.state}."
        self.view.clear()
        if command == "next":
            self.index = (self.index + 1) % len(self.settings["targets"])
            self._status("ready")
        else:
            self._status(command)
            self.job = self.pool.submit(self._execute, command)
        return True, self.state

    def _poll(self):
        """Drain keyboard events and report finished jobs on the manager executor."""
        if self.job is not None and self.job.done():
            try:
                self._status(self.job.result())
            except Exception as error:
                self.node.get_logger().error(f"Task failed: {error}")
                self._status("failed - reset or retry")
            finally:
                self.job = None
        if self.keyboard is None:
            return
        try:
            was_bound = self.keyboard.window is not None
            for command in self.keyboard.poll():
                accepted, message = self.command(command)
                if not accepted:
                    self.node.get_logger().warning(message)
            if not was_bound and self.keyboard.window is not None:
                self.node.get_logger().info("MuJoCo window shortcuts active.")
        except Exception as error:
            self.node.get_logger().warning(f"Window shortcuts lost. Use ROS services. {error}")
            self.keyboard.close()
            self.keyboard = None

    def _execute(self, command):
        """Use a fresh task node so each operation has its own subscriptions and TF buffer."""
        node = rclpy.create_node("visual_pick_place", use_global_arguments=False,
                                 parameter_overrides=[Parameter("use_sim_time", value=True)])
        try:
            if command == "reset":
                WorldReset(node).observe()
                planner = MoveItPlanner(node, self.pipeline, self.tool)
                planner.remove()
                planner.replace_obstacles([])
                planner.setup_scene(static_geometry(self.scene, planner.frame))
                planner.finger_contact(False)
                return "ready"
            return self._attempt(node, command)
        finally:
            # Humble keeps action waitables alive beyond Node.destroy_node().
            for waitable in list(node.waitables):
                if isinstance(waitable, ActionClient):
                    waitable.destroy()
            node.destroy_node()

    def _attempt(self, node, command):
        """Run a fresh observation and save a separate report for every request."""
        experiment = self.settings["experiment"]
        output = None
        if experiment["save_results"]:
            suffix = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            output = Path(experiment["output_dir"]) / f"{suffix}_{command}"
            output.mkdir(parents=True, exist_ok=False)
            self.node.get_logger().info(f"Output: {output}")
        target = self.target
        query = TargetQuery(text=target.get("text"), pixel_uv=target.get("pixel_uv"),
                            box_xyxy=target.get("box_xyxy"), fallback_text=target.get("fallback_text"))
        args = SimpleNamespace(infer_only=command == "preview", plan_only=False,
                               observation=None, candidates=None, output=output,
                               scene=self.settings["scene"], mesh=target.get("mesh"),
                               placement_zone=target.get("zone"))
        report = {"success": False, "target": target["name"], "command": command,
                  "camera_model": self.settings["camera_model"]}
        start = time.monotonic()
        try:
            run(node, self.scene, self.pipeline, args, report, query,
                observer=self.view, on_stage=self._status)
            report["success"] = True
            return "preview ready" if args.infer_only else "motion done | Ctrl+R reset"
        except Exception as error:
            report["error"] = str(error)
            raise
        finally:
            if output:
                report["wall_seconds"] = round(time.monotonic() - start, 3)
                (output / "result.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    def close(self):
        """Release shortcuts and stop the task worker before destroying its publishers."""
        if self.keyboard:
            self.keyboard.close()
        self.pool.shutdown(wait=True, cancel_futures=True)


def main():
    """Spin the manager separately from the synchronous task's default ROS executor."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("pid", type=int)
    parser.add_argument("--route")
    parser.add_argument("--scene_key")
    parser.add_argument("--strategy")
    parser.add_argument("--camera-model")
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    settings = load_interactive(args.config, route=args.route, scene=args.scene_key, strategy=args.strategy)
    settings["camera_model"] = args.camera_model or settings.get("camera_model", "auto")
    rclpy.init()
    node = rclpy.create_node("visual_grasping_session")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    manager = TaskManager(node, settings, args.pid)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
        manager.close()
        executor.shutdown()
        node.destroy_node()


if __name__ == "__main__":
    main()
