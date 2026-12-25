"""Exercise 3D global planning contracts without installing a search algorithm."""

from importlib.util import find_spec
from pathlib import Path
import runpy
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import yaml

from d1_max_slam.global_planning import PlanningSession, planning_config


ROOT = Path(__file__).resolve().parents[1]
START = (1.0, 2.0, 0.4, 0.0, 0.0, 0.0, 1.0)
GOAL = (1.0, 2.0, 3.4, 0.0, 0.0, 1.0, 0.0)
LANDING = (4.0, 2.0, 1.9, 0.0, 0.0, 1.0, 0.0)


class PlanningTest(unittest.TestCase):
    """Cover file resolution, 3D poses and the one-request-at-a-time contract."""

    def setUp(self):
        """Create a disposable map with a backend-specific extension."""
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.experiment = self.root / "profile.yaml"
        self.map = self.root / "office.testmap"
        self.map.write_bytes(b"test")
        self.profile = {
            "task": "global_planning", "algorithm": "test_planner",
            "map": {"path": self.map.name, "frame": "building"},
            "start": {"mode": "manual", "position": list(START[:3]), "orientation": list(START[3:])},
            "goal": {"mode": "manual", "position": list(GOAL[:3]), "orientation": list(GOAL[3:])},
        }

    def live(self):
        """Build a planner session that waits for tracking and a topic goal."""
        self.profile.update(start={"mode": "localization", "max_age_s": 0.5}, goal={"mode": "topic"})
        return PlanningSession(planning_config(self.profile, self.experiment))

    def test_map_and_profile(self):
        """Keep planning assets separate from localization-specific PCD rules."""
        self.assertEqual(planning_config(self.profile, self.experiment).map_path, self.map)
        self.profile["map"]["path"] = "missing"
        with self.assertRaises(ValueError):
            planning_config(self.profile, self.experiment)
        self.assertEqual(planning_config(self.profile, self.experiment, str(self.map)).map_path, self.map)
        for change in ({"task": "mapping"}, {"use_sim_time": "false"}, {"base_frame": "building"},
                       {"map": {"origin": "first_base"}}, {"map": {"frame": "/building"}},
                       {"start": {"mode": "localization", "max_age_s": -1}},
                       {"goal": {"mode": "manual", "position": [0, 1], "orientation": list(GOAL[3:])}},
                       {"start": {"mode": "topic"}}, {"goal": {"mode": "topic", "position": [0, 1, 2]}}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                planning_config({**self.profile, **change}, self.experiment, str(self.map))

    def test_overlapping_floors(self):
        """Keep Z and orientation even when start and goal share XY coordinates."""
        session = PlanningSession(planning_config(self.profile, self.experiment))
        request = session.poll(0.0)
        self.assertEqual((request.start, request.goal), (START, GOAL))
        self.assertIsNone(session.poll(1.0))
        route = (START, LANDING, GOAL)
        self.assertTrue(session.finish(request, route, 2.0))
        self.assertEqual((session.status, session.path), ("succeeded", route))
        self.assertFalse(session.finish(request, None, 3.0))
        self.assertIsNone(session.poll(4.0))

    def test_pose_freshness(self):
        """Require a fresh pose after loss, clock rewind and tracking recovery."""
        session = self.live()
        session.set_goal("building", GOAL)
        session.set_pose("building", START, 1.0)
        session.set_tracking("tracking")
        self.assertIsNone(session.poll(1.0))
        session.set_pose("building", START, 1.0)
        stale = session.poll(1.1)
        self.assertFalse(session.finish(stale, [GOAL], 1.6))
        self.assertEqual(session.status, "waiting_for_localization")
        session.set_pose("building", START, 2.0)
        self.assertIsNone(session.poll(1.0))
        session.set_pose("building", START, 2.1)
        request = session.poll(2.2)
        session.set_pose("building", LANDING, 2.3)
        self.assertEqual(request.start, START)
        self.assertTrue(session.finish(request, [START, LANDING, GOAL], 2.4))
        self.assertIsNone(session.poll(2.5))
        session.set_tracking("lost")
        self.assertEqual(session.path, ())
        session.set_tracking("tracking")
        self.assertIsNone(session.poll(2.6))
        session.set_pose("building", LANDING, 2.7)
        pending = session.poll(2.7)
        session.set_tracking("initializing")
        self.assertFalse(session.finish(pending, [GOAL], 2.8))

    def test_goal_preemption(self):
        """Ignore a late reply even when both requests have identical endpoints."""
        session = self.live()
        session.set_tracking("tracking")
        session.set_pose("building", START, 1.0)
        self.assertIsNone(session.poll(1.1))
        session.set_goal("building", GOAL)
        first = session.poll(1.1)
        session.set_goal("building", GOAL)
        second = session.poll(1.2)
        self.assertFalse(session.finish(first, [START], 1.3))
        self.assertTrue(session.finish(second, None, 1.4))
        self.assertEqual((session.status, session.path), ("no_path", ()))
        session.set_goal("building", LANDING)
        request = session.poll(1.4)
        self.assertFalse(session.fail(first))
        self.assertTrue(session.fail(request))
        self.assertEqual(session.status, "failed")

    def test_invalid_inputs(self):
        """Reject mismatched frames and unusable paths without retaining old waypoints."""
        session = self.live()
        session.set_tracking("tracking")
        with self.assertRaises(ValueError):
            session.set_pose("odom", START, 1.0)
        session.set_pose("building", START, 1.0)
        session.set_goal("building", GOAL)
        session.finish(session.poll(1.0), [START, GOAL], 1.1)
        with self.assertRaises(ValueError):
            session.set_goal("odom", GOAL)
        self.assertEqual(session.path, ())
        for route in ([], [(1, 2)], [(1, 2, 3, 0, 0, 0, 0)], [(*START[:2], float("nan"), *START[3:])]):
            session.set_goal("building", GOAL)
            with self.subTest(route=route), self.assertRaises(ValueError):
                session.finish(session.poll(1.2), route, 1.2)
            self.assertEqual((session.status, session.path), ("failed", ()))

    @unittest.skipUnless(find_spec("ament_index_python"), "Requires ROS 2 launch")
    def test_launch_dispatch(self):
        """Resolve one planning adapter without a LiDAR, simulator or bag player."""
        from launch import LaunchContext
        from launch.actions import IncludeLaunchDescription

        setup = runpy.run_path(str(ROOT / "launch/experiment.launch.py"))["setup"]
        context = LaunchContext()
        context.launch_configurations.update(
            experiment_config=str(self.experiment), algorithm_config="", dashboard_topics="false", map_path="",
        )
        self.experiment.write_text(yaml.safe_dump(self.profile))
        adapter = self.root / "launch/algorithms/test_planner/global_planning.launch.py"
        adapter.parent.mkdir(parents=True)
        params = self.root / "config/algorithms/test_planner.yaml"
        params.parent.mkdir(parents=True)
        params.write_text("{}")
        with patch.dict(setup.__globals__, get_package_share_directory=Mock(return_value=str(self.root))):
            with self.assertRaisesRegex(ValueError, "Unknown global_planning"):
                setup(context)
            adapter.touch()
            action, = setup(context)
            self.assertIsInstance(action, IncludeLaunchDescription)
            args = dict(action.launch_arguments)
            self.assertEqual(args["map_path"], str(self.map))
            self.assertEqual(args["map_frame"], "building")
            self.assertEqual(args["algorithm_config"], str(params))
            self.assertEqual(args["use_sim_time"], "false")
            context.launch_configurations["dashboard_topics"] = "true"
            with self.assertRaises(ValueError):
                setup(context)

    @unittest.skipUnless(find_spec("rclpy"), "Requires ROS 2 messages and QoS")
    def test_ros_bridge(self):
        """Check topic bindings, request dispatch and retained path withdrawal."""
        from builtin_interfaces.msg import Time
        from std_msgs.msg import String

        from d1_max_slam.global_planning_ros import PlanningBridge, path_message, pose_values

        node = Mock()
        stamp = Time(sec=10)
        clock = node.get_clock.return_value.now.return_value
        clock.nanoseconds = 10_000_000_000
        clock.to_msg.return_value = stamp
        paths, statuses = Mock(), Mock()
        node.create_publisher.side_effect = [paths, statuses]
        submit = Mock()
        bridge = PlanningBridge(node, self.live().config, submit)
        callbacks = {call.args[1]: call.args[2] for call in node.create_subscription.call_args_list}
        tick = node.create_timer.call_args.args[1]
        route = (START, LANDING, GOAL)
        poses = path_message(route, "building", stamp).poses
        callbacks["/global_planning/goal"](poses[-1])
        tick()
        submit.assert_not_called()
        callbacks["/localization/status"](String(data="tracking"))
        callbacks["/localization/pose"](poses[0])
        tick()
        tick()
        submit.assert_called_once()
        request = submit.call_args.args[0]
        bridge.finish(request, route)
        result = paths.publish.call_args.args[0]
        self.assertEqual(tuple(map(pose_values, result.poses)), route)
        self.assertTrue(all(p.header.frame_id == "building" for p in result.poses))
        self.assertEqual(statuses.publish.call_args.args[0].data, "succeeded")
        callbacks["/localization/status"](String(data="lost"))
        self.assertFalse(paths.publish.call_args.args[0].poses)
        self.assertEqual(statuses.publish.call_args.args[0].data, "waiting_for_localization")
