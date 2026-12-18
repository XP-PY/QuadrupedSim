#!/usr/bin/env python3
"""Drive the simulated Nova 5 through MoveIt Servo using a local game controller."""

import math
from pathlib import Path
import signal
import time

from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers, SwitchController
from geometry_msgs.msg import TwistStamped
from mujoco_ros2_control_msgs.srv import ResetWorld
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Bool, Int8, String
from std_srvs.srv import Empty, Trigger
import yaml

from dobot_nova5_moveit.teleoperation import JOINTS
from dobot_nova5_moveit.teleoperation.mapping import Teleop, ZERO
from dobot_nova5_moveit.teleoperation.speed import SpeedControl

ARM = "nova5_group_controller"
HALTS = {-1: "SERVO ERROR", 2: "SINGULARITY", 4: "COLLISION", 5: "JOINT LIMIT"}


class Controller(Node):
    """Gate gamepad motion on simulation feedback, Servo state and window focus."""

    def __init__(self):
        """Create clients and subscriptions without sending any motion commands."""
        super().__init__("nova5_teleop")
        path = Path(self.declare_parameter("config", "").value)
        self.pad = Teleop(yaml.safe_load(path.read_text(encoding="utf-8")))
        self.speed = SpeedControl(self, self.pad)
        self.require_viewer = self.declare_parameter("require_viewer", True).value
        self.focus_time = self.joint_time = self.status_time = -math.inf
        self.joint_stamp = None
        self.stationary = False
        self.halt = self.warning = ""
        self.state = ""
        self.last_state = -math.inf
        self.twist = self.create_publisher(TwistStamped, "/servo_node/delta_twist_cmds", 1)
        self.display = self.create_publisher(String, "~/state", 1)
        self.create_subscription(Joy, "~/joy", self._joy, 5)
        self.create_subscription(JointState, "/joint_states", self._joints, 1)
        self.create_subscription(Int8, "/servo_node/status", self._status, 10)
        self.create_subscription(Bool, "~/focus", self._focus, 1)
        self.reset = self.create_client(ResetWorld, "/mujoco_ros2_control_node/reset_world")
        self.switch = self.create_client(SwitchController, "/controller_manager/switch_controller")
        self.controllers = self.create_client(ListControllers, "/controller_manager/list_controllers")
        self.start = self.create_client(Trigger, "/servo_node/start_servo")
        self.stop = self.create_client(Trigger, "/servo_node/stop_servo")
        self.clear = self.create_client(Empty, "/servo_node/reset_servo_status")

    def _focus(self, message):
        """Expire the display heartbeat immediately on loss of focus."""
        self.focus_time = time.monotonic() if message.data else -math.inf
        if not message.data:
            self.pad.invalidate()

    def _joints(self, message):
        """Require advancing simulation feedback from all six arm joints."""
        if (message.header.stamp != self.joint_stamp and set(message.name) == set(JOINTS)
                and len(message.position) == 6 and all(map(math.isfinite, message.position))):
            self.joint_time = time.monotonic()
            self.joint_stamp = message.header.stamp
            self.stationary = (len(message.velocity) == 6 and
                               all(abs(v) <= math.radians(.1) for v in message.velocity))

    def _status(self, message):
        """Latch hard stops even if Servo clears its status on the next cycle."""
        self.status_time = time.monotonic()
        self.warning = {1: "SINGULAR", 3: "NEAR OBJECT", 6: "SINGULAR"}.get(message.data, "")
        if message.data in HALTS:
            self.halt = HALTS[message.data]

    def _interlock(self, now):
        """Report the first missing prerequisite for joystick operation."""
        if self.require_viewer and now - self.focus_time > 0.25:
            return "FOCUS WINDOW"
        if now - self.joint_time > 0.15 or not self.get_clock().now().nanoseconds:
            return "NO FEEDBACK"
        if now - self.status_time > 0.3:
            return "WAIT SERVO"
        return ""

    def _joy(self, message):
        """Reject queued or delayed inputs using the gamepad driver's wall clock."""
        stamp = message.header.stamp
        age_ns = time.time_ns() - stamp.sec * 10**9 - stamp.nanosec
        if abs(age_ns) > 1e9 * self.pad.settings["input_timeout_s"]:
            self.pad.invalidate()
            return
        now = time.monotonic()
        self.pad.receive(message.axes, message.buttons, now, not self._interlock(now),
                         adjustable=self.speed.idle, switchable=self.stationary and not self.halt)

    def _publish(self, state, values=ZERO):
        """Publish at the control rate and send slower state updates to the display."""
        msg = TwistStamped()
        msg.header.frame_id = self.pad.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = values[:3]
        msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z = values[3:]
        self.twist.publish(msg)
        now = time.monotonic()
        if state != self.state or now - self.last_state >= 0.1:
            if state != self.state:
                self.get_logger().info(state)
            self.display.publish(String(data=state))
            self.speed.report(state)
            self.state, self.last_state = state, now

    def _call(self, client, request):
        """Call a simulation service from the main loop, failing closed on timeout."""
        if not client.wait_for_service(timeout_sec=15.):
            raise RuntimeError(f"Unavailable service: {client.srv_name}")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.)
        if not future.done():
            raise RuntimeError(f"Service timed out: {client.srv_name}")
        result = future.result()
        if not getattr(result, "success", True) or not getattr(result, "ok", True):
            raise RuntimeError(f"Service failed: {client.srv_name} {getattr(result, 'message', '')}")
        return result

    def _switch_arm(self, active):
        """Switch the simulated trajectory controller strictly across a world reset."""
        self._call(self.switch, SwitchController.Request(
            activate_controllers=[ARM] if active else [],
            deactivate_controllers=[] if active else [ARM],
            strictness=SwitchController.Request.STRICT, timeout=Duration(sec=3),
        ))

    def _reset_world(self):
        """Stop streaming, restore the simulated keyframe and discard pending inputs."""
        self._publish("RESETTING")
        self._call(self.stop, Trigger.Request())
        self._switch_arm(False)
        try:
            self._call(self.reset, ResetWorld.Request(keyframe="teleop"))
        finally:
            self._switch_arm(True)
        self._call(self.clear, Empty.Request())
        self._call(self.start, Trigger.Request())
        self.halt = ""
        self.pad.invalidate()

    def run(self):
        """Start only with MuJoCo services present, then dispatch at 50 Hz wall time."""
        if not self.reset.wait_for_service(timeout_sec=20.):
            raise RuntimeError("MuJoCo reset service unavailable.")
        deadline = time.monotonic() + 30.
        while rclpy.ok():
            controllers = self._call(self.controllers, ListControllers.Request()).controller
            if any(c.name == ARM and c.state == "active" for c in controllers):
                break
            if time.monotonic() > deadline:
                raise RuntimeError("Simulated arm controller did not activate.")
            time.sleep(0.1)
        self._call(self.start, Trigger.Request())
        self.pad.invalidate()
        next_tick = time.monotonic()
        while rclpy.ok():
            now = time.monotonic()
            if now < next_tick:
                rclpy.spin_once(self, timeout_sec=next_tick - now)
                continue
            next_tick = now + 0.02
            blocked = self._interlock(now)
            if blocked:
                self.pad.invalidate()
            state, values = self.pad.tick(now, blocked or self.halt)
            if self.warning and any(values):
                state = f"SLOW / {self.warning}"
            if self.pad.reset_requested and not blocked:
                self._reset_world()
            else:
                self._publish(state, values)


def main():
    """Run the simulator controller until launch shuts down."""
    signal.signal(signal.SIGINT, signal.default_int_handler)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Controller()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node._publish("STOPPED")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
