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
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPlanningScene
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


class NoPlan(RuntimeError):
    """A candidate is unreachable or the requested path is not valid."""


def check_cartesian_sweep(trajectory, start):
    """Reject joint windings on short tabletop Cartesian segments.

    Retiming can interpolate an IK branch change into many small steps. Check
    the full commanded excursion without wrapping the bounded revolute joints.
    """
    positions = dict(zip(start.joint_state.name, start.joint_state.position))
    initial = [positions[name] for name in trajectory.joint_names]
    path = np.asarray([initial, *(point.positions for point in trajectory.points)])
    if not np.isfinite(path).all() or np.any(np.ptp(path, axis=0) > math.pi):
        raise NoPlan("Cartesian path has invalid angles or a joint sweep above 180 degrees.")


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


class MoveItPlanner:
    """Plan arm trajectories against the shared Nova 5 MoveIt instance."""

    def __init__(self, node, config, tool):
        """Connect planning services and establish the flange-to-TCP transform."""
        self.node = node
        self.frame = config["planning_frame"]
        self.scale = float(config["velocity_scale"])
        self.flange_from_tcp = translated(tool["flange_to_tcp_m"])
        self.move_group = ActionClient(node, MoveGroup, "/move_action")
        self.cartesian = node.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.apply_service = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.get_service = node.create_client(GetPlanningScene, "/get_planning_scene")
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
        allow_pairs(matrix, [("tabletop", "base_link")], True)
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

    def attach(self, world_from_flange, *, center_m, size_m):
        """Attach the target box, given its center and extents in the planning frame."""
        dimensions = size_m.copy()
        # A small inset lets the estimated proxy touch its support at pickup.
        dimensions[2] = max(0.004, dimensions[2] - 0.004)
        flange_from_object = np.linalg.inv(world_from_flange) @ translated(center_m)
        object_geometry = collision_box(TARGET, FLANGE, dimensions, flange_from_object)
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

    def _motion(self, constraints, start):
        """Request an OMPL trajectory without starting its execution."""
        goal = MoveGroup.Goal()
        goal.request.group_name = "nova5_group"
        goal.request.start_state = start
        goal.request.goal_constraints = [constraints]
        goal.request.allowed_planning_time = 2.0
        goal.request.num_planning_attempts = 2
        goal.request.max_velocity_scaling_factor = self.scale
        goal.request.max_acceleration_scaling_factor = self.scale
        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        try:
            response = action(self.node, self.move_group, goal, 14.0)
        except RuntimeError as error:
            raise NoPlan(str(error)) from error
        trajectory = response.planned_trajectory.joint_trajectory
        if response.error_code.val != MoveItErrorCodes.SUCCESS or not trajectory.points:
            raise NoPlan(f"MoveIt pose planning returned {response.error_code.val}.")
        return trajectory

    def joints_to(self, target, start):
        """Plan to the observation joint positions in the Nova 5 joint order."""
        return self._motion(Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=float(value),
                            tolerance_above=0.008, tolerance_below=0.008, weight=1.0)
            for name, value in zip(JOINTS, target)
        ]), start)

    def pose_to(self, tcp, start):
        """Plan a collision-checked motion to a TCP target."""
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
        ), start)

    def straight_to(self, tcp, start):
        """Plan a complete Cartesian path with continuous collision checking."""
        request = GetCartesianPath.Request(
            header=Header(frame_id=self.frame), group_name="nova5_group", link_name=FLANGE,
            start_state=start, max_step=0.005, avoid_collisions=True,
            revolute_jump_threshold=0.14,
            max_velocity_scaling_factor=self.scale, max_acceleration_scaling_factor=self.scale,
            waypoints=[ros_pose(self.flange_pose(tcp))],
        )
        response = service(self.node, self.cartesian, request)
        solution = response.solution.joint_trajectory
        if response.error_code.val != MoveItErrorCodes.SUCCESS or response.fraction < 0.999 or not solution.points:
            raise NoPlan(f"Cartesian path covered {response.fraction:.1%} (code {response.error_code.val}).")
        check_cartesian_sweep(solution, start)
        return solution
