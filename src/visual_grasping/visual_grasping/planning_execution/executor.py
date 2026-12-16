"""Execute arm trajectories and width-based gripper requests over ROS actions."""

import numpy as np
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.action import ActionClient

from visual_grasping.planning_execution.ros_calls import action
from visual_grasping.tool_geometry import gap_for_position


class RosActions:
    """Use the existing trajectory action and the metric gripper opening action."""

    def __init__(self, node, tool):
        """Set up the action clients and read the physical jaw gap limits."""
        self.node = node
        self.tool = tool
        self.maximum = tool["max_gap_m"]
        self.minimum = tool["min_gap_m"]
        self.arm = ActionClient(node, FollowJointTrajectory,
                                "/nova5_group_controller/follow_joint_trajectory")
        self.jaw = ActionClient(node, GripperCommand, "/nova5_gripper/gripper_cmd")

    def move(self, trajectory, *, monitor=None):
        """Execute a trajectory and cancel it if the optional camera monitor raises."""
        duration = trajectory.points[-1].time_from_start
        seconds = duration.sec + duration.nanosec * 1e-9
        result = action(self.node, self.arm, FollowJointTrajectory.Goal(
            trajectory=trajectory, goal_time_tolerance=Duration(sec=2)
        ), max(25.0, seconds + 10.0), monitor=monitor)
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise RuntimeError(f"Arm tracking failed: {result.error_string}.")

    def grip(self, opening_m):
        """Request an inner gap in meters and return the measured inner gap."""
        if not self.minimum - 1e-6 <= opening_m <= self.maximum + 1e-6:
            raise ValueError(f"Requested jaw opening {opening_m:.3f} m is outside the travel range.")
        goal = GripperCommand.Goal()
        goal.command.position = float(opening_m)
        goal.command.max_effort = 28.0
        result = action(self.node, self.jaw, goal, 10.0)
        if not (result.reached_goal or result.stalled):
            raise RuntimeError("The gripper did not reach or hold a measurable gap.")
        return result.position

    def measure(self, state):
        """Return the inner gap from a fresh arm and gripper joint state."""
        joint = state.joint_state.name.index("left_finger_joint")
        return gap_for_position(self.tool, state.joint_state.position[joint])

    def close(self, opening_m):
        """Close in small gap increments and apply a short position preload at contact."""
        steps = max(1, int(np.ceil((opening_m - self.minimum) / 0.008)))
        for requested in np.linspace(opening_m, self.minimum, steps + 1)[1:]:
            actual = self.grip(requested)
            if actual > requested + 0.0025:
                return self.grip(max(self.minimum, actual - 0.009))
        return actual
