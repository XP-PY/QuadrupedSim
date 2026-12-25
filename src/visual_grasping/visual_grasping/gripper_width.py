#!/usr/bin/env python3
"""Expose a jaw-gap GripperCommand action over the simulated finger controller."""

import math

from action_msgs.msg import GoalStatus
from control_msgs.action import GripperCommand
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.task import Future
from sensor_msgs.msg import JointState

from visual_grasping.planning_execution.contact import PadContact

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
        self.contact = None
        group = ReentrantCallbackGroup()
        if self.declare_parameter("force_closure", False).value:
            self.contact = PadContact(dict(
                contact_force_n=self.declare_parameter("contact_force_n", 2.).value,
                contact_hold_s=self.declare_parameter("contact_hold_s", .06).value,
            ), {})
            self.fingers = None
            self.create_subscription(JointState, "/joint_states", self._finger_state, 5)
            self.create_subscription(JointState, "/nova5_gripper/pad_forces", self.contact.receive, 10)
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

    def _finger_state(self, state):
        """Keep the measured gap paired with its simulation timestamp."""
        if "left_finger_joint" in state.name:
            travel = state.position[state.name.index("left_finger_joint")]
            self.fingers = state.header.stamp.sec * 10**9 + state.header.stamp.nanosec, self._gap(travel)

    async def _wait_contact(self, handle, result):
        """Finish the outer action on stable pressure, cancellation or a native result.

        A loaded position controller keeps its command until the next opening
        replaces it. Cancelling that command on contact would remove preload.
        """
        done = Future()

        def poll():
            """Never accept a pressure reading with a stale or empty jaw measurement."""
            if done.done():
                return
            if result.done():
                done.set_result(None)
                return
            now = self.get_clock().now().nanoseconds
            if (self.fingers is None or handle.is_cancel_requested or not self.contact.stable(now)
                    or abs(now - self.fingers[0]) > 50_000_000):
                return
            gap = self.fingers[1]
            if self.minimum + .003 < gap < self.maximum - .001:
                done.set_result((gap, min(self.contact.loads)))

        timer = self.create_timer(.005, poll)
        try:
            return await done
        finally:
            self.destroy_timer(timer)
            self.contact.start_ns = None

    async def _execute(self, handle):
        """Relay one gap command and convert the driver's feedback and final position."""
        output = GripperCommand.Result()
        command = GripperCommand.Goal()
        gap = min(self.maximum, max(self.minimum, handle.request.command.position))
        command.command.position = position_for_gap(self.tool, gap)
        command.command.max_effort = handle.request.command.max_effort

        def feedback(message):
            """Publish the current driver state with its position expressed as a gap."""
            if not handle.is_active:
                return
            state = message.feedback
            handle.publish_feedback(GripperCommand.Feedback(
                position=self._gap(state.position), effort=state.effort,
                stalled=state.stalled, reached_goal=state.reached_goal,
            ))

        try:
            sensing = self.contact is not None and gap <= self.minimum + 1e-6
            if sensing:
                self.contact.begin(self.get_clock().now().nanoseconds)
            self.driver_goal = await self.driver.send_goal_async(
                command, feedback_callback=None if sensing else feedback)
            if not self.driver_goal.accepted:
                handle.abort()
                return output
            if handle.is_cancel_requested:
                await self.driver_goal.cancel_goal_async()
            pending = self.driver_goal.get_result_async()
            if sensing:
                held = await self._wait_contact(handle, pending)
                if held is not None and not handle.is_cancel_requested:
                    output.position, output.effort = held
                    output.stalled = True
                    handle.succeed()
                    return output
            response = await pending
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
