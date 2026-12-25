"""MoveIt planning and scene updates for the Nova 5."""

import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    AllowedCollisionEntry, AttachedCollisionObject, BoundingVolume, CollisionObject,
    Constraints, JointConstraint, MoveItErrorCodes, OrientationConstraint, PlanningScene,
    PlanningSceneComponents, PositionConstraint, RobotState,
)
from moveit_msgs.srv import (
    ApplyPlanningScene, GetCartesianPath, GetPlanningScene, GetPositionIK, GetStateValidity,
)
from rclpy.action import ActionClient
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header

from visual_grasping.planning_execution.ros_calls import action, service
from visual_grasping.tool_geometry import position_for_gap


JOINTS = tuple(f"joint{i}" for i in range(1, 7))
FINGERS = ("left_finger", "right_finger")
TARGET = "visual_grasp_target"
OBSTACLE_PREFIX = "visual_grasp_obstacle_"
FLANGE = "Link6"
GEOMETRY_ERRORS = {
    MoveItErrorCodes.PLANNING_FAILED, MoveItErrorCodes.INVALID_MOTION_PLAN,
    MoveItErrorCodes.START_STATE_IN_COLLISION, MoveItErrorCodes.START_STATE_VIOLATES_PATH_CONSTRAINTS,
    MoveItErrorCodes.GOAL_IN_COLLISION, MoveItErrorCodes.GOAL_VIOLATES_PATH_CONSTRAINTS,
    MoveItErrorCodes.GOAL_CONSTRAINTS_VIOLATED, MoveItErrorCodes.NO_IK_SOLUTION,
}


class NoPlan(RuntimeError):
    """A candidate is unreachable or the requested path is not valid."""

    def __init__(self, message, reason="no_path", **details):
        """Retain machine-readable rejection details for diagnostics and reselection."""
        super().__init__(message)
        self.reason = reason
        self.details = details


def check_result(code, message, **details):
    """Only allow candidate retries for geometric failures, never service failures."""
    if code == MoveItErrorCodes.SUCCESS:
        return
    if code in GEOMETRY_ERRORS:
        raise NoPlan(message, "moveit", code=code, **details)
    raise RuntimeError(message)


def validity_record(reply):
    """Keep the reported contact pairs without attributing a cause to an empty list."""
    pairs = {(c.contact_body_1, c.contact_body_2) for c in reply.contacts}
    return {"valid": reply.valid, "contacts": sorted(pairs)}


def check_cartesian_sweep(trajectory, start):
    """Reject joint windings on tabletop segments, including free-space plans.

    Retiming can interpolate an IK branch change into many small steps. Check
    the full commanded excursion without wrapping the bounded revolute joints.
    """
    positions = dict(zip(start.joint_state.name, start.joint_state.position))
    initial = [positions[name] for name in trajectory.joint_names]
    path = np.asarray([initial, *(point.positions for point in trajectory.points)])
    if not np.isfinite(path).all():
        raise NoPlan("Joint sweep contains non-finite angles.", "invalid_angles")
    spans = np.ptp(path, axis=0)
    index = int(np.argmax(spans))
    if spans[index] > math.pi:
        joint = trajectory.joint_names[index]
        degrees = math.degrees(spans[index])
        raise NoPlan(f"{joint} sweep {degrees:.1f} exceeds 180 degrees.", "joint_sweep",
                     joint=joint, sweep_deg=degrees)


def ros_pose(matrix):
    """Convert an SE(3) matrix to a ROS pose in meters and XYZW convention."""
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, matrix[:3, 3])
    q = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, q)
    return pose


def collision_box(name, frame, dimensions, matrix):
    """Create a MoveIt collision box with full extents and a reference pose."""
    return CollisionObject(
        id=name, header=Header(frame_id=frame), operation=CollisionObject.ADD, pose=ros_pose(matrix),
        primitives=[SolidPrimitive(type=SolidPrimitive.BOX, dimensions=dimensions.tolist())],
        primitive_poses=[ros_pose(np.eye(4))],
    )


def translated(point):
    """Return an identity transform translated to the supplied point."""
    matrix = np.eye(4)
    matrix[:3, 3] = point
    return matrix


def allow_pairs(matrix, pairs, allowed):
    """Set symmetric collision permissions while retaining the prior scene entries."""
    for a, b in pairs:
        for name in (a, b):
            if name not in matrix.entry_names:
                matrix.entry_names.append(name)
                for row in matrix.entry_values:
                    row.enabled.append(False)
                matrix.entry_values.append(AllowedCollisionEntry(
                    enabled=[False] * len(matrix.entry_names)
                ))
        a_id, b_id = matrix.entry_names.index(a), matrix.entry_names.index(b)
        matrix.entry_values[a_id].enabled[b_id] = allowed
        matrix.entry_values[b_id].enabled[a_id] = allowed


def nearest_winding(angle, measured, bounds):
    """Choose the closest equivalent angle inside a bounded revolute joint's limits."""
    lower, upper = bounds
    if not all(map(math.isfinite, (angle, measured, lower, upper))):
        raise NoPlan("Non-finite joint angle or limit.", "invalid_angles")
    first = math.ceil((lower - angle) / math.tau)
    last = math.floor((upper - angle) / math.tau)
    if first > last:
        raise NoPlan("No bounded joint equivalent for the IK target.", "joint_limit")
    turns = max(first, min(last, round((measured - angle) / math.tau)))
    return angle + math.tau * turns


class MoveItPlanner:
    """Plan arm trajectories against the shared Nova 5 MoveIt instance."""

    def __init__(self, node, config, tool, report=None):
        """Connect planning services and establish the flange-to-TCP transform."""
        self.node = node
        self.report = report if report is not None else {}
        self.mode = config.get("moveit", {}).get("path_mode", "legacy")
        self.report["path_mode"] = self.mode
        self.candidate = {}
        self.frame = config["planning_frame"]
        self.scale = float(config["velocity_scale"])
        self.goal_options = (config["ik_interp_mpc"] if config.get("control_strategy") == "ik_interp_mpc"
                             and config["ik_interp_mpc"].get("direct_grasp") else None)
        if self.goal_options and self.mode != "hybrid":
            raise ValueError("Direct grasp requires moveit.path_mode=hybrid.")
        self.flange_from_tcp = translated(tool["flange_to_tcp_m"])
        self.tool = tool
        self.move_group = ActionClient(node, MoveGroup, "/move_action")
        self.cartesian = node.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.apply_service = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.get_service = node.create_client(GetPlanningScene, "/get_planning_scene")
        self.validity = node.create_client(GetStateValidity, "/check_state_validity")
        self.ik = node.create_client(GetPositionIK, "/compute_ik")
        self.joints = None
        self.joint_subscription = node.create_subscription(JointState, "/joint_states", self._state, 10)
        self.collision_defaults = None

    def _state(self, message):
        """Keep the most recent state with all commanded joints."""
        positions = dict(zip(message.name, message.position))
        if all(joint in positions for joint in (*JOINTS, "left_finger_joint")):
            self.joints = message

    def state(self):
        """Return a fresh measured state for planning."""
        self.joints = None
        deadline = time.monotonic() + 5.0
        while self.joints is None and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        if self.joints is None:
            raise RuntimeError("No complete arm and gripper joint state arrived.")
        return RobotState(joint_state=self.joints, is_diff=True)

    def endpoint(self, state, trajectory):
        """Build a new planning start state from a trajectory's final joint positions."""
        positions = dict(zip(state.joint_state.name, state.joint_state.position))
        positions.update(zip(trajectory.joint_names, trajectory.points[-1].positions))
        return RobotState(is_diff=True, joint_state=JointState(
            name=list(positions), position=list(positions.values())
        ))

    def with_opening(self, state, opening_m, tool):
        """Predict the two symmetric finger positions without changing the measured state."""
        command = float(position_for_gap(tool, opening_m))
        names = list(state.joint_state.name)
        values = [command if name in ("left_finger_joint", "right_finger_joint") else position
                  for name, position in zip(names, state.joint_state.position)]
        return RobotState(is_diff=True, joint_state=JointState(name=names, position=values))

    def check_closure(self, start, *, preflight):
        """Check jaw closure at a fixed grasp pose with target finger contact allowed.

        Sample the full stroke at intervals of at most 2 mm since the actual
        contact width is unknown. Leave finger contact enabled for the grasp.

        Raises:
            NoPlan: A sampled gripper state is invalid in the current planning scene.
        """
        # Restoring the world object after a carry preflight can drop its
        # collision permissions. Only the two pads may contact the target.
        self.finger_contact(True)
        maximum, minimum = self.tool["max_gap_m"], self.tool["min_gap_m"]
        steps = max(1, math.ceil((maximum - minimum) / 0.002))
        for gap in np.linspace(maximum, minimum, steps + 1):
            state = self.with_opening(start, gap, self.tool)
            reply = service(self.node, self.validity, GetStateValidity.Request(robot_state=state))
            if not reply.valid:
                self._record("closure", "validity", preflight).update(
                    success=False, reason="closure", gap_m=float(gap), state=validity_record(reply)
                )
                self.finger_contact(False)
                raise NoPlan(f"Jaw closure is invalid at {gap * 1000:.1f} mm.", "closure")

    def mark_candidate(self, index, change):
        """Identify a library row and its optional local adjustment in later plans."""
        self.candidate = {"index": index, "adjustment": change}

    def _record(self, name, engine, preflight):
        """Start a record in the attempt report before calling MoveIt."""
        row = dict(self.candidate, segment=name, planner=engine, stage=self.report.get("stage"),
                   preflight=preflight, attempt=self.report.get("planning_attempts"))
        self.report.setdefault("planning", []).append(row)
        return row

    def _goal_ik(self, tcp, start, *, avoid_collisions):
        """Seed the flange IK request from this segment's measured or predicted state."""
        request = GetPositionIK.Request()
        goal = request.ik_request
        goal.group_name = "nova5_group"
        goal.ik_link_name = FLANGE
        goal.robot_state = start
        goal.pose_stamped.header.frame_id = self.frame
        goal.pose_stamped.pose = ros_pose(self.flange_pose(tcp))
        goal.timeout.nanosec = 100_000_000
        goal.avoid_collisions = avoid_collisions
        return service(self.node, self.ik, request, 1.0)

    def _diagnose(self, row, tcp, start):
        """Probe the start and one goal IK branch in the still-active planning scene.

        Unfiltered IK is solely a diagnostic query. No solution from this method
        is returned to a planner or executor. Endpoint contacts cannot prove which
        state blocked an intermediate waypoint.
        """
        try:
            if not self.validity.service_is_ready():
                return
            row["start"] = validity_record(service(
                self.node, self.validity, GetStateValidity.Request(robot_state=start), 1.0
            ))
            if not self.ik.service_is_ready():
                return
            result = self._goal_ik(tcp, start, avoid_collisions=False)
            row["goal_ik_code"] = result.error_code.val
            if result.error_code.val == MoveItErrorCodes.SUCCESS:
                state = RobotState(joint_state=result.solution.joint_state, is_diff=True)
                row["goal_probe"] = validity_record(service(
                    self.node, self.validity, GetStateValidity.Request(robot_state=state), 1.0
                ))
        except RuntimeError as error:
            row["diagnostic_error"] = str(error)

    def segment(self, name, tcp, start, *, scale=None, tracked=True, preflight=False):
        """Use the same planner policy for candidate screening and live motion."""
        free = (self.mode == "hybrid" and name in ("pregrasp", "transfer", "grasp")
                or name == "pregrasp" and not tracked)
        row = self._record(name, "ompl" if free else "cartesian", preflight)
        began = time.monotonic()
        try:
            plan = self.pose_to if free else self.straight_to
            trajectory = plan(tcp, start, scale=scale)
            check_cartesian_sweep(trajectory, start)
            if name == "grasp":
                from .goal_path import shape_goal_path

                trajectory = shape_goal_path(self, start, trajectory, tcp, self.goal_options, row)
                check_cartesian_sweep(trajectory, start)
            row.update(success=True, points=len(trajectory.points))
            return trajectory
        except NoPlan as error:
            row.update(success=False, reason=error.reason, message=str(error), **error.details)
            if error.reason in ("moveit", "partial", "no_path"):
                self._diagnose(row, tcp, start)
            raise
        except RuntimeError as error:
            row.update(success=False, reason="planning_error", message=str(error))
            raise
        finally:
            row["elapsed_s"] = round(time.monotonic() - began, 4)

    def apply(self, *, objects=(), attached=(), matrix=None):
        """Apply a scene diff for static, world, attached, or allowed collision geometry."""
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = list(objects)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = list(attached)
        if matrix is not None:
            scene.allowed_collision_matrix = matrix
        if not service(self.node, self.apply_service, ApplyPlanningScene.Request(scene=scene)).success:
            raise RuntimeError("MoveIt rejected the planning scene update.")

    def setup_scene(self, static_objects):
        """Add static environment geometry and allow the fixed arm mount contact."""
        components = PlanningSceneComponents(components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
        matrix = service(self.node, self.get_service, GetPlanningScene.Request(
            components=components
        )).scene.allowed_collision_matrix
        static_objects = list(static_objects)
        support = "arm_pedestal" if any(obj.id == "arm_pedestal" for obj in static_objects) else "tabletop"
        allow_pairs(matrix, [(support, "base_link")], True)
        self.collision_defaults = matrix
        self.apply(objects=static_objects, matrix=matrix)

    def replace_obstacles(self, boxes):
        """Replace only this task's observed obstacles, including those from prior runs.

        Args:
            boxes: Pairs of center and full size in planning-frame XYZ meters.
                An empty sequence clears all previously observed boxes.
        """
        components = PlanningSceneComponents(components=PlanningSceneComponents.WORLD_OBJECT_NAMES)
        world = service(self.node, self.get_service, GetPlanningScene.Request(
            components=components
        )).scene.world
        objects = [
            collision_box(f"{OBSTACLE_PREFIX}{index}", self.frame, size, translated(center))
            for index, (center, size) in enumerate(boxes)
        ]
        current = {obj.id for obj in objects}
        for obj in world.collision_objects:
            if obj.id.startswith(OBSTACLE_PREFIX) and obj.id not in current:
                objects.append(CollisionObject(
                    id=obj.id, header=Header(frame_id=self.frame), operation=CollisionObject.REMOVE
                ))
        if objects:
            self.apply(objects=objects)

    def finger_contact(self, allowed):
        """Control whether the two fingers may touch the target in MoveIt."""
        allow_pairs(self.collision_defaults, [(finger, TARGET) for finger in FINGERS], allowed)
        self.apply(matrix=self.collision_defaults)

    def attach(self, world_from_flange, *, center_m, size_m, mesh=None):
        """Attach registered CAD or a depth box using the flange at grasp time.

        Only the two finger links may touch the payload. The palm, camera
        and moving linkage remain collision checked during transport.
        """
        flange_from_world = np.linalg.inv(world_from_flange)
        if mesh is not None:
            object_geometry = mesh.world_object(FLANGE)
            object_geometry.pose = ros_pose(flange_from_world @ mesh.supported_pose())
        else:
            dimensions = size_m.copy()
            # A small inset lets the estimated proxy touch its support at pickup.
            dimensions[2] = max(0.004, dimensions[2] - 0.004)
            object_geometry = collision_box(TARGET, FLANGE, dimensions, flange_from_world @ translated(center_m))
        attached = AttachedCollisionObject(link_name=FLANGE, object=object_geometry,
                                           touch_links=list(FINGERS))
        self.apply(attached=[attached])

    def remove(self):
        """Remove this task's object from both world and attached collision sets."""
        remove = CollisionObject(id=TARGET, header=Header(frame_id=self.frame),
                                 operation=CollisionObject.REMOVE)
        components = PlanningSceneComponents(components=(
            PlanningSceneComponents.WORLD_OBJECT_NAMES
            | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        ))
        scene = service(self.node, self.get_service, GetPlanningScene.Request(
            components=components
        )).scene
        held = any(body.object.id == TARGET for body in scene.robot_state.attached_collision_objects)
        if held:
            self.apply(attached=[AttachedCollisionObject(link_name=FLANGE, object=remove)])
        if held or any(body.id == TARGET for body in scene.world.collision_objects):
            self.apply(objects=[remove])

    def flange_pose(self, tcp):
        """Convert a TCP target pose into the flange pose used by the stock SRDF."""
        return tcp @ np.linalg.inv(self.flange_from_tcp)

    def _motion(self, constraints, start, *, scale=None):
        """Request an OMPL trajectory without starting its execution."""
        goal = MoveGroup.Goal()
        goal.request.pipeline_id = "ompl"
        goal.request.group_name = "nova5_group"
        goal.request.start_state = start
        goal.request.goal_constraints = [constraints]
        goal.request.allowed_planning_time = 2.0
        goal.request.num_planning_attempts = 2
        factor = self.scale if scale is None else float(scale)
        if not 0 < factor <= 1:
            raise ValueError("OMPL motion scaling must be in (0, 1].")
        goal.request.max_velocity_scaling_factor = factor
        goal.request.max_acceleration_scaling_factor = factor
        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        response = action(self.node, self.move_group, goal, 14.0, planning_only=True)
        trajectory = response.planned_trajectory.joint_trajectory
        code = response.error_code.val
        check_result(code, f"MoveIt pose planning returned {code}.")
        if not trajectory.points:
            raise NoPlan("OMPL returned an empty path.", code=code)
        return trajectory

    def joints_to(self, target, start):
        """Plan to the observation joint positions in the Nova 5 joint order."""
        return self._motion(Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=float(value),
                            tolerance_above=0.008, tolerance_below=0.008, weight=1.0)
            for name, value in zip(JOINTS, target)
        ]), start)

    def pose_to(self, tcp, start, *, scale=None):
        """Plan a collision-checked motion to a TCP target on a nearby IK branch."""
        if self.mode == "hybrid":
            # A pose-only OMPL goal can sample a different wrist winding on every
            # retry. Resolve the branch before planning and bound the final error.
            result = self._goal_ik(tcp, start, avoid_collisions=True)
            code = result.error_code.val
            check_result(code, f"Collision-checked goal IK returned {code}.", query="ik")
            joints = result.solution.joint_state
            positions = dict(zip(joints.name, joints.position))
            if getattr(self, "goal_options", None):
                from .path import path_model

                model = path_model(self)
                measured = dict(zip(start.joint_state.name, start.joint_state.position))
                for name, bounds in zip(model.names(), model.position_limits()):
                    positions[name] = nearest_winding(positions[name], measured[name], bounds)
            return self._motion(Constraints(joint_constraints=[
                JointConstraint(joint_name=name, position=positions[name],
                                tolerance_above=0.0002, tolerance_below=0.0002, weight=1.0)
                for name in JOINTS
            ]), start, scale=scale)

        pose = ros_pose(self.flange_pose(tcp))
        region = BoundingVolume(primitives=[
            SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.002])
        ], primitive_poses=[pose])
        tolerance = math.radians(2)
        return self._motion(Constraints(
            position_constraints=[PositionConstraint(header=Header(frame_id=self.frame), link_name=FLANGE,
                                                     constraint_region=region, weight=1.0)],
            orientation_constraints=[OrientationConstraint(
                header=Header(frame_id=self.frame), link_name=FLANGE, orientation=pose.orientation,
                absolute_x_axis_tolerance=tolerance, absolute_y_axis_tolerance=tolerance,
                absolute_z_axis_tolerance=tolerance, weight=1.0,
            )],
        ), start, scale=scale)

    def straight_to(self, tcp, start, *, scale=None):
        """Plan one collision-checked Cartesian path with optional per-request scaling.

        The override scales both joint velocity and acceleration limits for this
        request only. Later insertion and transfer calls retain the planner default.
        """
        factor = self.scale if scale is None else float(scale)
        if not 0 < factor <= 1:
            raise ValueError("Cartesian motion scaling must be in (0, 1].")
        request = GetCartesianPath.Request(
            header=Header(frame_id=self.frame), group_name="nova5_group", link_name=FLANGE,
            start_state=start, max_step=0.005, avoid_collisions=True,
            revolute_jump_threshold=0.14,
            max_velocity_scaling_factor=factor, max_acceleration_scaling_factor=factor,
            waypoints=[ros_pose(self.flange_pose(tcp))],
        )
        response = service(self.node, self.cartesian, request)
        solution = response.solution.joint_trajectory
        code = response.error_code.val
        message = f"Cartesian path covered {response.fraction:.1%} (code {code})."
        check_result(code, message, fraction=response.fraction)
        if not 0.999 <= response.fraction <= 1.0 or not solution.points:
            raise NoPlan(message, "partial", code=code, fraction=response.fraction)
        return solution
