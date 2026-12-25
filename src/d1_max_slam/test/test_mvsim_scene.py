"""Check MVSim conversions and the generated stairwell without starting ROS."""

from importlib.util import find_spec
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


ROOT = Path(__file__).resolve().parents[3]
STAIRS = ROOT / "sim/scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell"


class SceneConversionTest(unittest.TestCase):
    """Check world coordinates independently of downloaded scene files."""

    @unittest.skipUnless(find_spec("mujoco"), "Requires MuJoCo")
    def test_upper_door(self):
        """Leave doorways open at the local floor height on upper floors."""
        with patch.object(sys, "path", [str(ROOT / "scripts/d1_max_slam"), *sys.path]):
            import build_mvsim_scene as builder

        source = b"""<mvsim_world>
        <element class="vertical_plane">
          <x0>0</x0><y0>0</y0><x1>4</x1><y1>0</y1><z>3.5</z>
          <height>3</height><thickness>0.1</thickness><color>#aaaaaa</color>
          <door position="0.5" width="1" z_min="0" z_max="2.1"/>
        </element></mvsim_world>"""
        scene = builder.build_scene("stairwell", source)
        lintels = [g for g in scene.find("worldbody") if float(g.get("pos").split()[0]) == 2]
        self.assertEqual(len(lintels), 1)
        center = float(lintels[0].get("pos").split()[2])
        half_height = float(lintels[0].get("size").split()[2])
        self.assertAlmostEqual(center - half_height, 5.6)

    def test_replay_profiles(self):
        """Keep the quick check on the same non-looping route as the full replay."""
        full = yaml.safe_load((STAIRS / "config.yaml").read_text())
        clip = yaml.safe_load((STAIRS / "dog_floors_short.yaml").read_text())
        self.assertEqual(clip.pop("replay_range_s"), [24.0, 48.0])
        self.assertEqual(full, clip)
        self.assertFalse(full["repeat"])
        self.assertEqual(full["trajectory_tum"], "dog_floors.gt_200hz.tum")
        self.assertEqual(full["environment"], "scene.xml")


@unittest.skipUnless(find_spec("mujoco") and (STAIRS / "scene.xml").is_file(), "Requires the MuJoCo stairwell.")
class StairwellTest(unittest.TestCase):
    """Verify the full, locally generated benchmark scene and its route."""

    def test_flights_and_landings(self):
        """Probe all treads from above the landing to catch a sealed stairwell."""
        import mujoco

        model = mujoco.MjModel.from_xml_path(str(STAIRS / "scene.xml"))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)

        def surface(x, y, z):
            """Return the elevation of the first surface below a world point."""
            geom_id = np.empty(1, dtype=np.int32)
            depth = mujoco.mj_ray(model, data, np.array([x, y, z]), np.array([0., 0., -1.]),
                                  None, True, -1, geom_id)
            self.assertGreaterEqual(depth, 0)
            return z - depth

        for floor in (0., 3.5, 7.):
            self.assertAlmostEqual(surface(-10., 0., floor + 1), floor)
        for floor in (0., 3.5):
            self.assertAlmostEqual(surface(13.35, 0., floor + 3.8), floor + 1.75)
            for i in range(10):
                # The first riser in each flight is rounded in the source XML.
                first = surface(9.64 + 0.28 * i, -1.15, floor + 3.3)
                second = surface(12.16 - 0.28 * i, 1.15, floor + 4.0)
                self.assertAlmostEqual(first, floor + (i + 1) * 0.175, delta=0.0051)
                self.assertAlmostEqual(second, floor + (i + 11) * 0.175, delta=0.0051)

    def test_dog_floors(self):
        """Check the official time grid, floor sequence and pitch on both stair directions."""
        poses = np.loadtxt(STAIRS / "dog_floors.gt_200hz.tum")
        self.assertEqual(poses.shape, (45721, 8))
        np.testing.assert_allclose(np.diff(poses[:, 0]), 0.005, atol=1e-9)
        np.testing.assert_allclose(poses[np.array([0, 35, 50, 90, 120, 180, 210]) * 200, 3],
                                   [0, 1.75, 3.5, 5.25, 7, 3.5, 0], atol=0.02)
        pitch = Rotation.from_quat(poses[:, 4:]).as_euler("xyz", degrees=True)[:, 1]
        self.assertLess(pitch.min(), -27)
        self.assertGreater(pitch.max(), 27)


@unittest.skipUnless(find_spec("mujoco") and (STAIRS / "scene.xml").is_file()
                     and (ROOT / "sim/robots/d1_max/robot.xml").is_file(), "Requires D1 Max and the stairwell.")
class StandingCollisionTest(unittest.TestCase):
    """Check the shared D1 stance and fixed-pose collision scoring without ROS."""

    @classmethod
    def setUpClass(cls):
        """Compile the real stairwell and collision proxies once."""
        with patch.object(sys, "path", [str(ROOT / "scripts/d1_max_slam"), *sys.path]):
            import stairwell_planning

        cls.planning = stairwell_planning
        cls.model, cls.origin = stairwell_planning.collision_scene()

    def test_shared_height(self):
        """Keep both planner profiles and the map origin consistent with the generated stance."""
        height = self.model.key("standing").qpos[2]
        algorithms = self.planning.CONFIG / "algorithms"
        original = yaml.safe_load((algorithms / "pct_planner_original.yaml").read_text())
        tron2 = yaml.safe_load((algorithms / "pct_planner.yaml").read_text())
        self.assertAlmostEqual(original["adapter"]["base_height"], height)
        self.assertAlmostEqual(tron2["wrapper"]["path_height_offset"], height)
        self.assertAlmostEqual(self.origin[2] + self.planning.A[2], height)
        _, old = self.planning.collision_scene("home")
        self.assertAlmostEqual(old[2] + self.planning.A[2], self.model.key("home").qpos[2])
        self.assertEqual(np.count_nonzero(self.model.geom_group == 3), 17)

    def corridor(self, y, dz=0.0):
        """Score a one-meter level path at a known lateral and vertical offset."""
        path = np.array([[x, y, self.planning.A[2] + dz, 0, 0, 0, 1] for x in (5, 6)])
        with TemporaryDirectory() as folder:
            return self.planning.check_path(self.model, self.origin, path, Path(folder) / "trace.csv")

    def test_tire_support(self):
        """Allow touching the floor, but record a one-centimeter wheel penetration."""
        level = self.corridor(0)
        self.assertEqual(level["n_whole_body_contacts"], 0)
        self.assertAlmostEqual(level["min_clearance_m"], self.model.key("standing").qpos[2])
        low = self.corridor(0, -0.01)
        self.assertEqual(low["n_wheel_contacts"], low["samples"])
        self.assertEqual(low["n_leg_contacts"] + low["n_base_contacts"], 0)
        self.assertAlmostEqual(low["max_whole_body_overlap_m"], 0.01, delta=1e-5)

    def test_leg_clearance(self):
        """Detect a wall beside the legs while the narrower base still clears it."""
        side = self.corridor(0.97)
        self.assertEqual(side["n_base_contacts"], 0)
        self.assertGreater(side["n_leg_contacts"], 0)
        self.assertGreater(side["n_wheel_contacts"], 0)
        self.assertLessEqual(side["n_whole_body_contacts"], side["samples"])
        obstacles = self.planning.endpoint_obstacles(
            self.model, self.origin, [5, 0.97, self.planning.A[2]], [0, 0, 0, 1])
        self.assertIn("stairwell_0096", obstacles)
        self.assertGreater(self.corridor(1.1)["n_base_contacts"], 0)

    def test_start_overlap(self):
        """Isolate the position of a preview that starts inside the corridor wall."""
        with patch.object(sys, "path", [str(ROOT / "scripts/d1_max_slam"), *sys.path]):
            from score_stairwell_scan import start_contacts

        pose = np.array([5, 0, self.planning.A[2], 0, 0, 0, 1])
        displaced = pose.copy()
        displaced[1] = 1.1
        depths = start_contacts(self.model, self.origin, displaced, pose, pose)
        self.assertGreater(depths["scan"], 0)
        self.assertEqual(depths["scan"], depths["scan_xyz_localization_q"])
        self.assertEqual(depths["localization"] + depths["truth"] + depths["localization_xyz_scan_q"], 0)
        # A quarter turn changes the width of the box projected onto the corridor wall.
        pose[3:] = Rotation.from_euler("z", 90, degrees=True).as_quat()
        depths = start_contacts(self.model, self.origin, displaced, pose, pose)
        self.assertAlmostEqual(depths["scan"], depths["scan_with_localization_pitch"])
        self.assertAlmostEqual(depths["scan_xyz_localization_q"], depths["scan_with_localization_yaw"])
        self.assertGreater(depths["scan_with_localization_yaw"], depths["scan"])


@unittest.skipUnless(find_spec("mujoco"), "Requires MuJoCo for the shared scene checks.")
class LocalWindowTest(unittest.TestCase):
    """Keep preempted routes and superseded local previews in the correct denominator."""

    def test_scan_overrides(self):
        """Keep both horizon settings in sync and isolate configuration and TF across trials."""
        with patch.object(sys, "path", [str(ROOT / "scripts/d1_max_slam"), *sys.path]):
            from tune_scan import load_trials

        with TemporaryDirectory() as directory:
            path = Path(directory) / "trials.yaml"
            path.write_text("short: {horizon: 2, collision: 4}\nbase: {}\n")
            trials = load_trials(path)
            self.assertEqual(trials["short"][0], "scan_planner")
            params = trials["short"][1]["scan_planner_node"]["ros__parameters"]
            base = trials["base"][1]["scan_planner_node"]["ros__parameters"]
            for key in ("fsm.planning_horizon", "manager.planning_horizon"):
                self.assertEqual(params[key], 2.0)
                self.assertIsInstance(params[key], float)
                self.assertEqual(base[key], 7.5)
            self.assertNotEqual(params["grid_map.sliding_map_frame_id"], base["grid_map.sliding_map_frame_id"])
            self.assertEqual(params["optimization.lambda_collision"], 4.0)
            self.assertEqual(base["optimization.lambda_collision"], 1.0)
            trials = load_trials(ROOT / "src/d1_max_slam/config/benchmarks/scan_tron2.yaml")
            self.assertEqual(trials["tron2"][0], "scan_planner_tron2")
            native = trials["tron2"][1]["scan_planner_node"]["ros__parameters"]
            matched = trials["matched"][1]["scan_planner_node"]["ros__parameters"]
            for key in ("fsm.planning_horizon", "fsm.thresh_replan", "manager.planning_horizon",
                        "manager.max_vel", "manager.max_acc", "optimization.max_vel", "optimization.max_acc",
                        "grid_map.double_cylinder_radius", "grid_map.double_cylinder_offset"):
                self.assertEqual(native[key], matched[key])
            trials = load_trials(ROOT / "src/d1_max_slam/config/benchmarks/scan_spacing.yaml")
            self.assertEqual(trials["s30"][1]["adapter"]["reference_spacing_m"], 0.30)
            self.assertEqual(trials["h25"][1]["adapter"]["reference_spacing_m"], 0.0)
            for text in ("{}", "../a: {}", "a: {horizon: true}", "a: {up: .nan}", "a: {collision: 0}",
                         "a: {spacing: -0.2}", "a: {algorithm: scan_planner_tron2, spacing: 0.3}",
                         "a: {x: 1}", "a: {algorithm: ../foo}"):
                path.write_text(text)
                with self.assertRaises(ValueError):
                    load_trials(path)

    def test_community_scan_grid(self):
        """Cover all horizon and replan pairs while repeating one reference in each replay."""
        with patch.object(sys, "path", [str(ROOT / "scripts/d1_max_slam"), *sys.path]):
            from tune_scan import load_trials

        folder = ROOT / "src/d1_max_slam/config/benchmarks"
        pairs = []
        for batch in "abc":
            trials = load_trials(folder / f"scan_grid_{batch}.yaml")
            self.assertIn("h25r100", trials)
            for name, (algorithm, profile) in trials.items():
                self.assertEqual(algorithm, "scan_planner")
                self.assertEqual(profile["adapter"]["reference_spacing_m"], 0.20)
                params = profile["scan_planner_node"]["ros__parameters"]
                horizon, replan = params["fsm.planning_horizon"], params["fsm.thresh_replan"]
                self.assertEqual(params["manager.planning_horizon"], horizon)
                self.assertEqual(name, f"h{round(horizon * 10)}r{round(replan * 100)}")
                pairs.append((horizon, replan))
        expected = [(h, r) for h in (2.5, 3.0, 3.5, 4.0) for r in (0.30, 0.50, 0.75, 1.0)]
        self.assertCountEqual(pairs, expected + [(2.5, 1.0)] * 2)

    def test_community_native_diagnostics(self):
        """Measure acceptance latency separately from simulation time and match by namespace."""
        with patch.object(sys, "path", [str(ROOT / "scripts/d1_max_slam"), *sys.path]):
            from score_stairwell_scan import community_dispatches, path_deviation

        first, second = community_dispatches("""
[10.25] [bridge]: Dispatching SCAN route at 2.00s on /d1_max_slam/scan_ab/initial_path with 10/30 waypoints
[11.25] [bridge]: Dispatching SCAN route at 3.00s on /d1_max_slam/scan_cd/initial_path with 12/35 waypoints
[11.50] [d1_max_slam.scan_cd.scan_planner_node]: Reference path accepted
[11.51] [d1_max_slam.scan_ab.scan_planner_node]: Local target progress mismatch: distance=3.2
""")
        self.assertEqual((first["body_s"], first["points"], first["original"]), (2.0, 10, 30))
        self.assertIsNone(first["acceptance_wall_s"])
        self.assertTrue(first["mismatch"])
        self.assertFalse(second["mismatch"])
        self.assertAlmostEqual(second["acceptance_wall_s"], 0.25)
        route = np.array([[0, 0, 0], [1, 0, 0], [1, 0, 0], [1, 0, 1]])
        samples = np.array([[0, 0, 0], [0.5, 0, 0.5], [1, 0, 1]])
        self.assertAlmostEqual(path_deviation(route, samples), 0.5)

    def test_tron2_native_diagnostics(self):
        """Do not attribute delayed worker logs or missing target progress to the next route."""
        with patch.object(sys, "path", [str(ROOT / "scripts/d1_max_slam"), *sys.path]):
            from score_stairwell_scan import tron2_diagnostics

        first, second = tron2_diagnostics("""
Dispatching SCAN route at 2.200000s on /d1_max_slam/scan_ab/initial_path
[d1_max_slam.scan_ab.scan_planner_node]: Reject reference path: first point is 0.736m from current pose
Dispatching SCAN route at 5.000000s on /d1_max_slam/scan_cd/initial_path
[d1_max_slam.scan_cd.scan_planner_node]: Reference start error: xy=0.180m; apply uniform Z alignment -0.012m
[d1_max_slam.scan_ab.scan_planner_node]: Reference-path local target is occupied and no safe replacement was found
[d1_max_slam.scan_cd.scan_planner_node]: [reference path] progress=0.52/3.40m error=0.2m target=3.40m
""")
        self.assertTrue(first["rejected"] and first["no_target"])
        self.assertEqual(first["start_xy_m"], 0.736)
        self.assertFalse(first["progress"])
        self.assertFalse(second["rejected"] or second["no_target"])
        self.assertEqual(second["z_shift_m"], -0.012)
        self.assertEqual(second["progress"][0]["target_m"], 3.4)

    def test_progress(self):
        """Use height to distinguish stacked floors and measure reversal in path order."""
        with patch.object(sys, "path", [str(ROOT / "scripts/d1_max_slam"), *sys.path]):
            from score_stairwell_scan import dispatch_projection, projected_advance

        route = np.array([[0, 0, 0], [2, 0, 0], [2, 0, 0], [2, 0, 3], [0, 0, 3]])
        self.assertAlmostEqual(projected_advance(route, [[0.5, 0, 3], [1.5, 0, 3]]), -1.0)
        self.assertAlmostEqual(projected_advance(route, [[0.5, 0, 0], [0.5, 0, 3]]), 6.0)
        # The TRON2 XY diagnostic breaks ties in favor of the later floor.
        stacked = np.array([[0, 0, 0], [2, 0, 0], [2, 1, 1], [2, 0, 3], [0, 0, 3]])
        projection = dispatch_projection(stacked, np.array([0.5, 0, 0]))
        self.assertAlmostEqual(projection["arc_m"], 5.5)
        self.assertAlmostEqual(projection["dz_m"], 3.0)
        self.assertIsNone(dispatch_projection(stacked[:1], np.zeros(3)))

    def test_scan_denominators(self):
        """Keep missing, short and superseded predictions separate from one-meter passes."""
        with patch.object(sys, "path", [str(ROOT / "scripts/d1_max_slam"), *sys.path]):
            from score_stairwell_scan import common_samples, counts, summarize

        curve = dict(length_m=1.2, advance_m=1.1, active_length_m=0.4, first_half_hit=False,
                     first_meter_hit=False, active_samples=7, active_hits=0, n_base_contacts=0,
                     n_whole_body_contacts=0)
        case = dict(size=3, first_delay_s=0.3, group="flight", states=[], curves=[curve])
        cases = dict(missing=dict(case, curves=[], states=["blocked"], first_delay_s=None),
                     short=dict(case, curves=[dict(curve, length_m=0.7, advance_m=-0.2)]),
                     good=dict(case, curves=[curve, dict(curve, active_hits=1, n_base_contacts=1)]))
        summary = dict(results=cases, totals=dict(all=counts(cases.values())), loss_empty=True)
        cases["loss"] = dict(case, group="probe")
        with TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / "algorithm.yaml").write_bytes(
                (ROOT / "src/d1_max_slam/config/algorithms/scan_planner.yaml").read_bytes())
            (folder / "scan.log").write_text("")
            row = summarize("base", folder, summary)
        self.assertEqual((row["cases"], row["produced"], row["clear_meter"]), (3, 2, 1))
        self.assertEqual((row["sampled"], row["first_active_hit"], row["any_active_hit"]), (2, 0, 1))
        self.assertEqual((row["backwards"], row["blocked"]), (1, 1))
        left = {k: dict(sampled=k != "missing") for k in cases if k != "loss"}
        right = {k: dict(sampled=k != "short") for k in left}
        self.assertEqual(common_samples(dict(left=left, right=right)), ["good"])

    def test_match_windows(self):
        """Associate by native stamps despite delayed receipt and reject output during a gap."""
        with patch.object(sys, "path", [str(ROOT / "scripts/d1_max_slam"), *sys.path]):
            from score_stairwell_scan import match_windows

        paths = [dict(event="path", published_s=stamp, size=size, case=name)
                 for stamp, size, name in [(1, 5, "a"), (2, 0, "b"), (3, 7, "b")]]
        local = [dict(event=kind, time_s=2.1, start_s=1.95, size=2) for kind in ("trajectory", "path")]
        windows = match_windows(paths, local, 6)
        self.assertEqual(windows["a"]["curves"], [dict(local[0], replaced_s=2)])
        self.assertEqual(windows["b"]["curves"], [])
        with self.assertRaises(ValueError):
            match_windows(paths, local[:1], 6)
        with self.assertRaises(ValueError):
            match_windows(paths, [dict(e, start_s=2) for e in local], 6)
        instant = [dict(e, start_s=2, time_s=2) for e in local]
        with self.assertRaises(ValueError):
            match_windows(paths, instant, 6)
        instant.append(dict(event="trajectory", time_s=2, start_s=2, size=0))
        curve = match_windows(paths, instant, 6)["a"]["curves"][0]
        self.assertTrue(curve["withdrawn_at_start"])
        self.assertEqual(curve["replaced_s"], curve["start_s"])
        terminal = [dict(e, start_s=6, time_s=6) for e in local]
        curve = match_windows(paths, terminal, 6)["b"]["curves"][0]
        self.assertTrue(curve["at_replay_end"])
        self.assertEqual(curve["replaced_s"], curve["start_s"])
        with self.assertRaises(ValueError):
            match_windows(paths[:-1], terminal, 6)
        with self.assertRaises(ValueError):
            match_windows(paths, [dict(e, start_s=6.1, time_s=6.1) for e in terminal], 6)


if __name__ == "__main__":
    unittest.main()
