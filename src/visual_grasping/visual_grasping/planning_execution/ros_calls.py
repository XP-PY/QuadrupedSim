"""Bounded waits for the ROS services and actions used by the task."""

import rclpy
from action_msgs.msg import GoalStatus


def wait(node, future, seconds):
    """Wait for one future while the standalone task continues servicing subscriptions."""
    rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
    if not future.done():
        raise RuntimeError(f"ROS request timed out after {seconds:g} seconds.")
    return future.result()


def service(node, client, request, seconds=8.0):
    """Call a service with bounds on both discovery and response time."""
    if not client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError(f"Service is unavailable: {client.srv_name}.")
    return wait(node, client.call_async(request), seconds)


def action(node, client, goal, seconds=30.0):
    """Send one goal, cancel on timeout, and return a successful action result."""
    if not client.wait_for_server(timeout_sec=8.0):
        raise RuntimeError("The required action server is unavailable.")
    pending = client.send_goal_async(goal)
    try:
        handle = wait(node, pending, 5.0)
    except RuntimeError:
        # If the server accepts late, request cancellation as soon as the handle arrives.
        def cancel_late(future):
            """Cancel an accepted goal whose acknowledgment arrived after timeout."""
            if future.exception() is None and future.result().accepted:
                future.result().cancel_goal_async()

        pending.add_done_callback(cancel_late)
        rclpy.spin_once(node, timeout_sec=0.1)
        raise
    if not handle.accepted:
        raise RuntimeError("The action server rejected the goal.")
    try:
        response = wait(node, handle.get_result_async(), seconds)
    except (RuntimeError, KeyboardInterrupt):
        handle.cancel_goal_async()
        rclpy.spin_once(node, timeout_sec=0.1)
        raise
    if response.status != GoalStatus.STATUS_SUCCEEDED:
        result = response.result
        code = getattr(result, "error_code", "")
        raise RuntimeError(f"The action ended with status {response.status}, result {code}.")
    return response.result
