"""Bounded Dobot V4 transactions with a nonblocking stop acknowledgement."""

import math
import re
import select
import socket
import time
import weakref

from .sdk import official_sdk

PERIOD = 0.025
SERVO_P_PERIOD = 0.030
PERIODS = {"servoj": PERIOD, "servop": SERVO_P_PERIOD}
BACKEND_LABELS = {"servoj": "MoveIt ServoJ", "servop": "Dobot ServoP"}
PORT = 29999


class Rejected(RuntimeError):
    """Report a negative acknowledgement from the controller."""


def command_api(transport):
    """Use the official V4 command methods without their reconnect-and-replay loop.

    Only the transport hook differs. Never allow the SDK to automatically
    reconnect and resend a time-sensitive command on an ambiguous write.
    """
    class Commands(official_sdk().DobotApiDashboard):
        """Bind the SDK client to the bounded transport owned by this session."""

        def __init__(self, channel):
            """Avoid opening a second socket or retaining the session on exit."""
            self.socket_dobot = 0
            self._channel = weakref.proxy(channel)

        def sendRecvMsg(self, string):
            """Send a permitted SDK transaction exactly once, with a bounded reply."""
            self._channel._exchange(string)

    return Commands(transport)


class Dashboard:
    """Serialize requests except for urgent disable and never retry motion."""

    def __init__(self, address):
        """Open a new command connection only after an explicit operator action."""
        self._api = command_api(self)
        self.sock = socket.create_connection((address, PORT), timeout=1.)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.moving = False
        self.owned = False
        self.stop_pending = False
        self._buffer = bytearray()
        self._pending_pose = None

    def close(self):
        """Release the connection after stopping and disabling any owned session."""
        self.sock.close()

    def idle_channel(self):
        """Check an owned, idle socket for a hangup or an unsolicited reply.

        Silence cannot prove connectivity. A disable request still requires
        a matching acknowledgement and subsequent disabled feedback.
        """
        if not self.owned or self.moving or self.stop_pending or self._buffer.strip():
            return False
        readable, _, errors = select.select([self.sock], [], [self.sock], 0)
        return not readable and not errors

    def _reply(self, command, deadline=None, allow_next=False):
        """Consume one matching V4 reply, retaining fragments between polls.

        Args:
            command: Exact request echoed by the controller.
            deadline: Monotonic deadline, or None for a nonblocking poll.
            allow_next: Permit buffered bytes for an already sent disable request.

        Returns:
            True for a successful acknowledgement, False if more data is needed.

        Raises:
            OSError: On timeout, disconnect or a malformed or mismatched reply.
            Rejected: If the command was explicitly refused by the controller.
        """
        name = command.split("(")[0]
        while b";" not in self._buffer:
            if len(self._buffer) >= 4096:
                raise OSError(f"{name} reply exceeded the size limit.")
            remaining = 0. if deadline is None else deadline - time.monotonic()
            if remaining < 0:
                raise TimeoutError(f"{name} reply exceeded its deadline.")
            self.sock.settimeout(remaining)
            try:
                part = self.sock.recv(4096 - len(self._buffer))
            except BlockingIOError:
                if deadline is None:
                    return False
                raise
            except TimeoutError as error:
                raise TimeoutError(f"{name} reply timed out.") from error
            if not part:
                raise ConnectionError(f"Controller disconnected during {name}.")
            self._buffer.extend(part)
        end = self._buffer.index(b";") + 1
        reply = self._buffer[:end].decode("ascii", errors="replace").strip()
        del self._buffer[:end]
        match = re.fullmatch(r"(-?\d+),\s*\{[^{};]*\},\s*([^;]+);", reply)
        echo = match[2].replace(" ", "") if match else None
        if command == "Stop()" and self._pending_pose is not None:
            # Stop can overtake our read of one outstanding point. Never
            # interpret that point as a Stop confirmation or skip other replies.
            pending, self._pending_pose = self._pending_pose, None
            if echo == pending:
                if int(match[1]) != 0:
                    raise Rejected(f"ServoP rejected with code {match[1]}.")
                return self._reply(command, deadline, allow_next)
        if echo != command:
            raise OSError(f"Unmatched {name} response: {reply[:160]}")
        if not allow_next and self._buffer.strip():
            self._buffer.clear()
            raise OSError(f"Unexpected extra data after {name}.")
        if deadline is not None and time.monotonic() > deadline:
            raise TimeoutError(f"{name} reply exceeded its deadline.")
        if int(match[1]) != 0:
            raise Rejected(f"{name} rejected with code {match[1]}.")
        return True

    def _send(self, command, timeout):
        """Bound transmission separately and never replay an ambiguous write."""
        self.sock.settimeout(timeout)
        try:
            self.sock.sendall(command.encode("ascii"))
        except OSError as error:
            raise OSError(f"Failed to send {command.split('(')[0]}: {error}") from error

    def _call(self, command, timeout):
        """Send one request and match replies in wire order, including urgent disable."""
        if self.stop_pending and command != "DisableRobot()":
            raise OSError("Only disable is allowed while waiting for Stop.")
        deadline = time.monotonic() + timeout
        self._send(command, timeout)
        if self.stop_pending:
            # Send disable immediately on operator request or fault. A delayed Stop
            # reply may precede the disable reply in the same TCP segment.
            self._reply("Stop()", deadline, allow_next=True)
            self.stop_pending = False
        self._reply(command, deadline)

    def _exchange(self, command):
        """Restrict SDK transport to the operator actions and bounded follow commands."""
        name = command.partition("(")[0]
        if name == "Stop":
            self._send(command, 0.040)
            return
        if name == "ServoP" and self.owned:
            self._send(command, 0.040)
            self._pending_pose = command
            return
        timeouts = {"RequestControl": 2., "EnableRobot": 5., "DisableRobot": 3.,
                    "ServoJ": .040}
        if name not in timeouts or (name.startswith("Servo") and not self.owned):
            raise Rejected("Unexpected or unowned SDK command.")
        self._call(command, timeouts[name])

    def request_control(self):
        """Request TCP control only while the operator holds the dedicated key."""
        self._api.RequestControl()

    def enable(self, payload=None):
        """Request checked enable for a configured tool, otherwise preserve bare-arm mode."""
        if payload is None:
            self._api.EnableRobot()
        else:
            self._api.EnableRobot(*payload, isCheck=1)
        self.owned = True

    def _servo(self, backend, values):
        """Send one absolute V4 target, never replaying an ambiguous write."""
        if self.stop_pending or self._pending_pose is not None:
            raise OSError("Cannot move while waiting for Stop or ServoP.")
        name = BACKEND_LABELS[backend]
        if not self.owned or len(values) != 6 or not all(map(math.isfinite, values)):
            raise ValueError(f"{name} requires an owned session and six finite values.")
        if backend == "servoj":
            # Truncate so rounding cannot cross a URDF bound at an endpoint.
            values = [math.trunc(math.degrees(x) * 1e6) / 1e6 for x in values]
        method = self._api.ServoJ if backend == "servoj" else self._api.ServoP
        # Mark the attempt before sending. A lost reply does not rule out execution.
        self.moving = True
        method(*values, t=PERIODS[backend])

    def move(self, positions):
        """Transmit six checked absolute joint positions supplied in radians."""
        self._servo("servoj", positions)

    def move_pose(self, pose):
        """Send one User 0 / Tool 0 point in mm and degrees for poll_pose to confirm."""
        self._servo("servop", pose)

    def poll_pose(self):
        """Poll one outstanding ServoP without blocking input or retrying the point."""
        if self.stop_pending or self._pending_pose is None:
            raise OSError("No active ServoP to poll.")
        try:
            if not self._reply(self._pending_pose):
                return False
        except Rejected:
            self._pending_pose = None
            raise
        self._pending_pose = None
        return True

    def stop(self):
        """Send Stop once and leave its reply to the monitored control loop."""
        if self.moving:
            self.moving = False
            self._api.Stop()
            self.stop_pending = True

    def poll_stop(self):
        """Check the pending Stop reply without blocking input or feedback checks."""
        if self.stop_pending:
            try:
                self.stop_pending = not self._reply("Stop()")
            except Rejected:
                self.stop_pending = False
                raise
        return not self.stop_pending

    def disable(self):
        """Disable only a robot enabled by this session."""
        if self.owned:
            self._api.DisableRobot()
            self.owned = self.moving = False


class AlarmChannel(Dashboard):
    """Restrict a separate operator-confirmed transaction to clear and optional disable."""

    def __init__(self, address):
        """Open an unowned channel that cannot take control or transmit motion."""
        super().__init__(address)
        self._expected = "ClearError()"

    def _exchange(self, command):
        """Consume each permission before sending, even if the reply never arrives."""
        if command != self._expected:
            raise Rejected("Unexpected alarm recovery command.")
        self._expected = None
        self._call(command, 1. if command == "ClearError()" else 3.)
        if command == "ClearError()":
            self._expected = "DisableRobot()"

    def clear_error(self):
        """Send one operator-requested clear through the official V4 SDK."""
        self._api.ClearError()

    def disable_after_clear(self):
        """Complete a confirmed clear only after fresh, enabled idle feedback."""
        self._api.DisableRobot()
