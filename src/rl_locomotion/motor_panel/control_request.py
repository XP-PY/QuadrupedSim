"""Manual ROS 2 control ownership and SDK settings for the panel bridge."""

from functools import partial
from math import isfinite
import os
import secrets
from select import select
from time import monotonic

from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from robot_common_interface.action import ControlServerSwitchControl as Switch
from std_srvs.srv import SetBool


class Confirmation:
    """Bind one operator confirmation to a recent RK frame and unchanged conditions."""

    def __init__(self):
        """Start with no eligible frame."""
        self.clear()

    def clear(self):
        """Invalidate every outstanding copy of this operation's ticket."""
        self.ticket = self.context = None
        self.recent = {}

    def issue(self, stamp, context):
        """Keep a ticket stable while the same operation remains eligible."""
        if self.context != context:
            self.clear()
            self.context = context
            self.ticket = secrets.token_hex(12)
        now = monotonic()
        self.recent = {s: t for s, t in self.recent.items() if now - t < 0.5}
        self.recent[stamp] = now
        return self.ticket

    def consume(self, ticket, stamp):
        """Consume a single confirmation, rejecting stale or replayed input."""
        valid = (self.ticket == ticket and stamp in self.recent
                 and monotonic() - self.recent[stamp] < 0.5)
        self.clear()
        return valid


class SdkSwitch:
    """Send one explicit SetBool request independently of the ownership Action."""

    def __init__(self, node):
        """Create a service client without changing the current setting."""
        self.client = node.create_client(SetBool, "/robot_lowlevel_server/set_enable")
        self.confirmation = Confirmation()
        self.pending = self.attempt = self.target = None
        self.phase = "idle"
        self.message = ""
        self.deadline = 0.0

    def submit(self, ticket, stamp, target, enabled):
        """Recheck the confirmed state and submit exactly one manual setting."""
        if self.pending is not None:
            return
        self.attempt, self.target = ticket, target
        self.message = ""
        same_state = self.confirmation.context == (enabled,)
        if (not self.confirmation.consume(ticket, stamp) or not same_state
                or not self.client.service_is_ready()):
            self.phase = "blocked"
            return
        try:
            self.pending = self.client.call_async(SetBool.Request(data=target))
            self.deadline = monotonic() + 3.0
            self.phase = "pending"
        except Exception as exc:
            self.phase, self.message = "unknown", type(exc).__name__

    def poll(self):
        """Report completion or uncertainty so the reader can query is_enabled again."""
        if self.pending is None:
            return False
        try:
            if self.pending.done():
                response = self.pending.result()
                self.phase = "success" if response.success else "failed"
                self.message = response.message[:200]
            elif monotonic() >= self.deadline:
                # Stop tracking this reply. The firmware may still complete the write.
                self.client.remove_pending_request(self.pending)
                self.phase = "unknown"
            else:
                return False
        except Exception as exc:
            self.phase, self.message = "unknown", type(exc).__name__
        self.pending = None
        return True

    def snapshot(self, stamp, enabled):
        """Expose the service response separately from the measured SDK flag."""
        available = self.client.service_is_ready()
        if available and self.pending is None:
            self.confirmation.issue(stamp, (enabled,))
        else:
            self.confirmation.clear()
        return dict(available=available, ticket=self.confirmation.ticket, attempt=self.attempt,
                    target=self.target, phase=self.phase, message=self.message)


class ControlRequest:
    """Track a single goal through acceptance, feedback, cancellation and termination.

    Run in the reader's single-threaded executor. Only the local ROS process
    constructs the goal. Never promote priority, retry a goal or cancel other goals.
    """

    LEVEL = Switch.Goal.LEVEL_LOW_LEVEL
    PRIORITY = Switch.Goal.PRIORITY_HIGH

    def __init__(self, node):
        """Create the action client without submitting a goal."""
        self.client = ActionClient(node, Switch, "/robot_control_server/switch_control")
        self.drive = None
        self.sdk = SdkSwitch(node)
        self.refresh_enabled = False
        self.name = "d1_panel_" + secrets.token_hex(4)
        self.confirmation = Confirmation()
        self.attempt = None
        self.phase = "idle"
        self.message = ""
        self.granted = self.lost = False
        self.busy = False
        self.handle = self.goal = self.result = self.cancel = None
        self.cancel_reason = ""
        self.cancel_requested = False
        self.cancel_deadline = 0.0
        self.buffer = b""

    def _finish(self, phase, message=""):
        """Record a terminal Action response independently of the controller topic."""
        self.phase = phase
        self.message = str(message)[:200]
        self.busy = False
        self.cancel_requested = False
        self.refresh_enabled = True
        self.handle = self.goal = self.result = self.cancel = None

    def _feedback(self, attempt, response):
        """Retain evidence of a grant even if the server immediately revokes it."""
        if not self.busy or attempt != self.attempt:
            return
        if response.feedback.state == Switch.Feedback.IN_CONTROL:
            if not self.granted or self.lost:
                self.refresh_enabled = True
            self.granted, self.lost = True, False
        elif response.feedback.state == Switch.Feedback.LOST_CONTROL:
            if not self.lost:
                self.refresh_enabled = True
            self.lost = True

    def _start(self):
        """Submit one high-priority goal after explicit confirmation and local checks."""
        self.phase = "requesting"
        self.busy = True
        self.cancel_requested = False
        goal = Switch.Goal(requester_name=self.name, level=self.LEVEL, priority=self.PRIORITY)
        self.goal = self.client.send_goal_async(goal, feedback_callback=partial(self._feedback, self.attempt))

    def _advance(self):
        """Poll the Action and honor a manual cancel even if acceptance arrives late."""
        if not self.busy:
            return
        if self.goal is not None and self.goal.done():
            goal, self.goal = self.goal, None
            self.handle = goal.result()
            if not self.handle.accepted:
                self._finish("rejected")
                return
            self.phase = "accepted"
            self.result = self.handle.get_result_async()
        if self.result is not None and self.result.done():
            future, self.result = self.result, None
            result = future.result()
            terminal = {GoalStatus.STATUS_CANCELED: "canceled", GoalStatus.STATUS_ABORTED: "aborted",
                        GoalStatus.STATUS_SUCCEEDED: "ended"}.get(result.status)
            if terminal:
                self._finish(terminal, result.result.message)
                return
            self.phase = "unknown"
        if self.cancel_requested and self.handle is not None:
            self.cancel_requested = False
            self.cancel = self.handle.cancel_goal_async()
            self.phase = "canceling"
            self.cancel_deadline = monotonic() + 3.0
        if self.cancel is not None and self.cancel.done():
            future, self.cancel = self.cancel, None
            if not future.result().goals_canceling:
                self.phase = "cancel_rejected"
        if self.phase == "canceling" and monotonic() >= self.cancel_deadline:
            self.phase = "unknown"

    def _poll(self):
        """Keep telemetry alive even when an Action future reports an error."""
        try:
            self._advance()
        except Exception as exc:
            # A communication failure is not evidence of rejection or release.
            self.phase = "unknown"
            self.message = type(exc).__name__

    def tick(self, eligible, owner, enabled):
        """Process manual verbs only. Eligibility checks apply to new goals only."""
        chunk = os.read(0, 512) if select([0], [], [], 0)[0] else None
        if chunk == b"":
            return False
        self.buffer += chunk or b""
        if len(self.buffer) > 1024:
            return False
        ready = eligible and owner in ("", "robot_remote")
        if self.confirmation.ticket and not ready:
            self.confirmation.clear()
        while b"\n" in self.buffer:
            line, self.buffer = self.buffer.split(b"\n", 1)
            words = line.decode("ascii", errors="replace").split()
            if self.drive and words and words[0] in ("jog", "jog_stop"):
                self.drive.receive(words)
            elif (self.busy and words == ["cancel", self.attempt]
                    and self.phase not in ("canceling", "cancel_pending")):
                self.cancel_reason = "manual"
                self.cancel_requested = True
                self.phase = "cancel_pending"
            elif len(words) == 4 and words[0] == "set_enable" and words[3] in ("0", "1"):
                self.sdk.submit(words[1], words[2], words[3] == "1", enabled)
            elif len(words) == 3 and words[0] == "apply" and not self.busy:
                self.attempt = words[1]
                self.granted = self.lost = False
                self.message = self.cancel_reason = ""
                valid = (self.confirmation.consume(self.attempt, words[2]) and ready
                         and self.client.server_is_ready())
                if valid:
                    try:
                        self._start()
                    except Exception as exc:
                        self.phase = "unknown"
                        self.message = type(exc).__name__
                else:
                    self._finish("blocked")
        self._poll()
        if self.sdk.poll():
            self.refresh_enabled = True
        return True

    @staticmethod
    def motion_quiet(msg):
        """Reject incomplete or moving samples before trying to transfer control."""
        return (len(msg.name) == len(set(msg.name)) == len(msg.velocity)
                == len(msg.position) == len(msg.effort) == 16
                and all(isfinite(v) for v in msg.position) and all(isfinite(v) for v in msg.effort)
                and all(isfinite(v) and abs(v) < 0.05 for v in msg.velocity))

    def snapshot(self, stamp, eligible, owner, enabled):
        """Issue short-lived sample references and expose observed action state."""
        available = self.client.server_is_ready()
        ready = eligible and owner in ("", "robot_remote") and available and not self.busy
        if ready:
            self.confirmation.issue(stamp, owner)
        else:
            self.confirmation.clear()
        return dict(name=self.name, phase=self.phase, message=self.message, busy=self.busy,
                    level=self.LEVEL, priority=self.PRIORITY,
                    granted=self.granted, lost=self.lost, available=available,
                    attempt=self.attempt, cancel_reason=self.cancel_reason,
                    ticket=self.confirmation.ticket, sdk=self.sdk.snapshot(stamp, enabled))

    def close(self):
        """Release local resources without sending a cancellation or an SDK write."""
        self.client.destroy()
