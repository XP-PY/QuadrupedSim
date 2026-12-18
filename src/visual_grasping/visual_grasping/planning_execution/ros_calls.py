"""Bounded waits for the ROS services and actions used by the task."""

import time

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


def action(node, client, goal, seconds=30.0, *, monitor=None, planning_only=False):
    """Wait for a goal while optionally servicing a camera monitor.

    The monitor must spin the task node while waiting for its next frame.
    If it raises, wait for a terminal action state before allowing a replan.
    A plan-only MoveGroup abort can carry a specific MoveIt error code.
    """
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
    result_future = handle.get_result_async()
    try:
        if monitor is None:
            response = wait(node, result_future, seconds)
        else:
            deadline = time.monotonic() + seconds
            while not result_future.done():
                if time.monotonic() >= deadline:
                    raise RuntimeError("Monitored trajectory timed out.")
                monitor()
            response = result_future.result()
    except (Exception, KeyboardInterrupt):
        if not result_future.done():
            wait(node, handle.cancel_goal_async(), 2.0)
        terminal = wait(node, result_future, 3.0)
        if terminal.status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED):
            raise RuntimeError(f"Could not stop the action cleanly (status {terminal.status}).")
        raise
    if (planning_only and response.status == GoalStatus.STATUS_ABORTED
            and response.result.error_code.val < 0):
        return response.result
    if response.status != GoalStatus.STATUS_SUCCEEDED:
        result = response.result
        code = getattr(result, "error_code", "")
        raise RuntimeError(f"The action ended with status {response.status}, result {code}.")
    return response.result
