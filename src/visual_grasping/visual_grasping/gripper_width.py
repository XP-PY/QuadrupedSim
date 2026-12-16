#!/usr/bin/env python3
"""Expose a jaw-gap GripperCommand action over the simulated finger controller."""

import math

from action_msgs.msg import GoalStatus
from control_msgs.action import GripperCommand
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from visual_grasping.tool_geometry import gap_for_position, position_for_gap


class GripperWidth(Node):
    """Translate metric inner-gap commands and feedback at the simulation boundary."""

    def __init__(self):
        """Publish a width-based action while allowing one active goal."""
        super().__init__("nova5_gripper_width")
        self.minimum = self.declare_parameter("minimum_opening_m", 0.012).value
        self.maximum = self.declare_parameter("maximum_opening_m", 0.074).value
        self.tool = {
            "max_gap_m": self.maximum,
            "link_radius_m": self.declare_parameter("link_radius_m", 0.0).value,
            "open_angle_rad": self.declare_parameter("open_angle_rad", 0.0).value,
        }
        self.active = False
        self.driver_goal = None
        group = ReentrantCallbackGroup()
        self.driver = ActionClient(self, GripperCommand, "/gripper_controller/gripper_cmd",
                                   callback_group=group)
        self.server = ActionServer(
            self, GripperCommand, "/nova5_gripper/gripper_cmd", self._execute,
            callback_group=group, goal_callback=self._accept, cancel_callback=self._cancel,
        )

    def _accept(self, request):
        """Accept a finite opening in the modeled travel range if the driver is ready."""
        opening = request.command.position
        if (self.active or not self.driver.server_is_ready() or not math.isfinite(opening)
                or not self.minimum - 1e-6 <= opening <= self.maximum + 1e-6):
            return GoalResponse.REJECT
        self.active = True
        return GoalResponse.ACCEPT

    def _cancel(self, _handle):
        """Forward cancellation to the active simulated joint goal."""
        if self.driver_goal is not None:
            self.driver_goal.cancel_goal_async()
        return CancelResponse.ACCEPT

    def _gap(self, travel):
        """Convert the driver's joint measurement to inner gap in meters."""
        return gap_for_position(self.tool, travel)

    async def _execute(self, handle):
        """Relay one gap command and convert the driver's feedback and final position."""
        output = GripperCommand.Result()
        command = GripperCommand.Goal()
        gap = min(self.maximum, max(self.minimum, handle.request.command.position))
        command.command.position = position_for_gap(self.tool, gap)
        command.command.max_effort = handle.request.command.max_effort

        def feedback(message):
            """Publish the current driver state with its position expressed as a gap."""
            state = message.feedback
            handle.publish_feedback(GripperCommand.Feedback(
                position=self._gap(state.position), effort=state.effort,
                stalled=state.stalled, reached_goal=state.reached_goal,
            ))

        try:
            self.driver_goal = await self.driver.send_goal_async(command, feedback_callback=feedback)
            if not self.driver_goal.accepted:
                handle.abort()
                return output
            if handle.is_cancel_requested:
                await self.driver_goal.cancel_goal_async()
            response = await self.driver_goal.get_result_async()
            result = response.result
            output.position = self._gap(result.position)
            output.effort = result.effort
            output.stalled = result.stalled
            output.reached_goal = result.reached_goal
            if handle.is_cancel_requested:
                handle.canceled()
            elif response.status == GoalStatus.STATUS_SUCCEEDED:
                handle.succeed()
            else:
                handle.abort()
            return output
        finally:
            self.active = False
            self.driver_goal = None


def main():
    """Run the simulated width action until ROS shuts down."""
    rclpy.init()
    node = GripperWidth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
