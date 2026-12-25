"""Sample MoveIt arm trajectories in robot and tool coordinates."""

import numpy as np
from rcl_interfaces.srv import GetParameters

from .candidate_checks import direct_grasp, lowest_finger_z
from .ros_calls import service


def path_model(planner):
    """Load the running move_group descriptions once, including its current tool."""
    if not hasattr(planner, "_path_model"):
        from _visual_grasping_path import PathModel

        client = planner.node.create_client(GetParameters, "/move_group/get_parameters")
        try:
            request = GetParameters.Request(names=["robot_description", "robot_description_semantic"])
            values = service(planner.node, client, request).values
            planner._path_model = PathModel(*(value.string_value for value in values), planner.frame)
            planner.path_urdf = values[0].string_value
            planner.path_srdf = values[1].string_value
        finally:
            planner.node.destroy_client(client)
    return planner._path_model


def joint_path(start, trajectory, names):
    """Reorder and densify the entire arm path, including the measured start."""
    initial = dict(zip(start.joint_state.name, start.joint_state.position))
    columns = [trajectory.joint_names.index(name) for name in names]
    points = [np.asarray([initial[name] for name in names])]
    for point in trajectory.points:
        end = np.asarray(point.positions)[columns]
        delta = end - points[-1]
        count = int(np.ceil(np.max(np.abs(delta)) / 0.025))
        if count:
            points.extend(np.linspace(points[-1], end, count + 1)[1:])
    return np.asarray(points)


def path_metrics(samples, jacobians, joints, margin):
    """Score only preflighted paths, saturating clearance benefits beyond the margin."""
    self_gap, world_gap, view = np.asarray(samples).T
    condition = np.linalg.cond(jacobians)
    # Remove dependence on the number of waypoints and cap singular values for JSON.
    worst = float(np.max(np.minimum(condition, 1e6)))
    travel = float(np.linalg.norm(np.diff(joints, axis=0), axis=1).sum())
    gaps = np.maximum(0., [self_gap.min(), world_gap.min()])
    # MoveIt returns the largest representable distance for an empty world.
    gaps = np.minimum(gaps, 1e3)
    visible = float(np.mean(view))
    clearance = np.minimum(gaps / margin, 1.)
    score = (.35 * clearance[0] + .25 * clearance[1] + .20 * visible
             + .10 / (1 + travel / np.pi) + .10 / (1 + worst / 17.))
    if not np.isfinite(score):
        raise RuntimeError("Non-finite approach path score.")
    return dict(score=float(score), self_m=float(gaps[0]), world_m=float(gaps[1]),
                min_visible_fraction=float(np.min(view)),
                visible_fraction=visible, worst_condition=worst, path_rad=travel, samples=len(joints))


class PathRanking:
    """Select a bounded set of executable CAD grasps using one frozen planning scene."""

    def __init__(self, planner, config, observation, mesh, report):
        """Start a new comparison for an initial pick or a stopped reselection."""
        self.planner = planner
        self.config = config
        self.observation = observation
        self.mesh = mesh
        self.options = config["preset"].get("ranking", {}) if mesh is not None else {}
        self.limit = self.options.get("candidates", 1)
        self.rows = report.setdefault("path_scores", []) if self.limit > 1 else []
        self.best = None
        self.best_rank = None
        self.attempts_left = self.options.get("extra_attempts", 6)
        self.model = None
        controller = config.get("ik_interp_mpc", {})
        self.preferences = controller.get("approach_ranking", {}) if direct_grasp(config) else {}
        self.needs_margin = False
        probes = controller.get("endpoint_ranking", {})
        self.probe = (self.limit > 1 and config.get("control_strategy") == "ik_interp_mpc"
                      and controller.get("direct_grasp", False) and probes.get("enabled", False))
        self.reserve_attempts = probes.get("extra_attempts", 0) if self.probe else 0

    def exhausted(self):
        """Stop at the candidate cap or after both preflight allowances run out."""
        return len(self.rows) >= self.limit or self.attempts_left + self.reserve_attempts == 0

    def allow_refinement(self):
        """Keep a feasible original unless both search budget and a reason to refine remain."""
        return self.best is None or (self.needs_margin and not self.exhausted())

    def allow(self, change):
        """Charge every additional preflight to the same search budget."""
        if self.best is None:
            return True
        if self.exhausted():
            return False
        if change and not self.rows[-1]["adjustment"] and not self.needs_margin:
            return False
        if self.attempts_left:
            self.attempts_left -= 1
        else:
            self.reserve_attempts -= 1
        return True

    def metrics(self, start, travel, descend):
        """Check full-open samples through travel and insertion under their respective ACMs."""
        from moveit_msgs.srv import GetPlanningScene
        from rclpy.serialization import serialize_message

        if self.model is None:
            self.model = path_model(self.planner)
            self.planner.finger_contact(False)
            scene = service(self.planner.node, self.planner.get_service, GetPlanningScene.Request()).scene
            self.snapshot = serialize_message(scene)
            if self.probe:
                from .control_strategies.mpc_control import checked_tcp

                self.tcp = checked_tcp(self.planner, self.model)
        # Preflight and execution share the model. Restore this comparison's
        # original scene even if an intervening plan used a payload snapshot.
        self.model.snapshot(self.snapshot)
        names = self.model.names()
        first = joint_path(start, travel, names)
        if descend is None:
            joints = first
        else:
            last = joint_path(self.planner.endpoint(start, travel), descend, names)
            joints = np.concatenate((first, last[1:]))
        positions = dict(zip(start.joint_state.name, start.joint_state.position))
        mesh = self.mesh
        vertices = mesh.vertices[::max(1, int(np.ceil(len(mesh.vertices) / 64)))]
        points = vertices @ mesh.transform[:3, :3].T + mesh.transform[:3, 3]
        height, width = self.observation.depth_m.shape
        samples, jacobians = self.model.evaluate(
            joints, positions["left_finger_joint"], len(first), points,
            self.observation.intrinsics, width, height,
        )
        row = path_metrics(samples, jacobians, joints, self.options["clearance_m"])
        if self.preferences.get("enabled"):
            # Use the final FK and the actual linkage over the complete stroke.
            # World distance along an open path does not bound finger clearance.
            goal = self.model.forward(joints[-1:])[0] @ self.planner.flange_from_tcp
            tool = self.planner.tool
            height = lowest_finger_z(goal, tool["max_gap_m"], tool) - mesh.support_z
            row["finger_clearance_m"] = float(height)
            if self.preferences.get("wrist_travel_weight", 0.):
                # Count reversals too. A small net rotation can hide a long wrist path.
                row["wrist_travel_rad"] = float(np.abs(np.diff(first[:, names.index("joint6")])).sum())
        if self.probe:
            from .endpoint_ranking import endpoint_metrics

            try:
                endpoint = endpoint_metrics(
                    self.model, self.tcp, joints[-1], jacobians[-1], positions["left_finger_joint"],
                    mesh, self.planner.tool, self.config,
                )
            finally:
                self.model.snapshot(self.snapshot)
            row.update(path_score=row["score"], endpoint=endpoint,
                       score=.65 * row["score"] + .35 * endpoint["score"])
        return row

    def consider(self, index, change, choice, start, paths):
        """Prefer sustained visibility and pad clearance before comparing IK probes."""
        if self.limit == 1:
            self.best = choice
            return True
        row = self.metrics(start, *paths)
        if self.preferences.get("enabled"):
            row["view_ok"] = row["min_visible_fraction"] >= self.preferences["min_visible_fraction"]
            row["clearance_ok"] = row["finger_clearance_m"] >= self.preferences["preferred_clearance_m"]
            weight = self.preferences.get("wrist_travel_weight", 0.)
            if weight:
                row.update(score_before_wrist=row["score"],
                           score=(1. - weight) * row["score"] + weight / (1. + row["wrist_travel_rad"] / np.pi))
        view, clearance = row.get("view_ok", True), row.get("clearance_ok", True)
        if self.probe:
            row["full_coverage"] = not row["endpoint"]["failures"]
            if view and clearance and row["full_coverage"]:
                self.reserve_attempts = 0
        row.update(index=index, adjustment=change, selected=False)
        self.rows.append(row)
        # A refinement must improve a preference to displace an original.
        # All rows have passed the hard collision and kinematic gates.
        rank = (view, clearance, not change, row.get("full_coverage", True), row["score"])
        if self.best_rank is None or rank > self.best_rank:
            for previous in self.rows[:-1]:
                previous["selected"] = False
            self.best_rank = rank
            self.needs_margin = not (view and clearance)
            self.best = choice
            row["selected"] = True
        return self.exhausted()
