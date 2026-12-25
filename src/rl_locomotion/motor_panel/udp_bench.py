"""Exchange full D1 commands and feedback on two private MuJoCo loopback sockets."""

from contextlib import ExitStack

from ..hardware.lowlevel import Ack, Command, Frame, HANDSHAKE, Kind, Reading, State, Target
from ..hardware.lowlevel_mock import MockServer, loopback_socket, stationary_state


class BenchLink:
    """Step the local mock on simulation time and check every received command.

    The peer is created here, never selected by a browser or a robot address.
    The unselected axes have explicit simulation targets and are welded in MuJoCo.
    """

    def __init__(self, scene):
        """Connect the two loopback sockets and require a matching handshake ACK."""
        self.scene = scene
        self.names = tuple(scene.names)
        self.server = MockServer()
        self.seq = self.clock = 0
        self.stats = dict(phase="ready", frames=0, states=0)
        self.feedback = None
        with ExitStack() as stack:
            self.client = stack.enter_context(loopback_socket())
            self.peer = stack.enter_context(loopback_socket())
            self.client.connect(self.peer.getsockname())
            self.peer.connect(self.client.getsockname())
            self.client.settimeout(0.05)
            self.peer.settimeout(0.05)
            reply = self._send(Kind.HANDSHAKE, HANDSHAKE)
            if reply != Frame(Kind.ACK, self.seq, self.clock, bytes([Ack.OK])):
                raise ValueError("Loopback handshake failed.")
            self.sockets = stack.pop_all()

    def _send(self, kind, payload=b""):
        """Deliver one real datagram and route it through the mock's session checks."""
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        data = Frame(kind, self.seq, self.clock, payload).pack()
        self.client.send(data)
        received, source = self.peer.recvfrom(2048)
        reply = self.server.receive(received, source, self.clock)
        if reply is not None:
            self.peer.send(reply)
            return Frame.unpack(self.client.recv(2048))
        return None

    def begin(self, index, q, target):
        """Capture a fresh simulation reference before selecting the test joint."""
        self.name = self.names[index]
        self.reference = {
            n: Target(float(q[i]), 0, 0, axis["kp"], axis["kd"])
            for i, (n, axis) in enumerate(zip(self.names, self.scene.axes, strict=True))
        }
        self.stats = dict(phase="running", name=self.name, frames=0, states=0, peakSpeed=0.0,
                          peakPosition=0.0, peakVelocity=0.0, restored=False)
        self.feedback = None
        self.goal = Target(*target)
        return self.command(self.goal[:3])

    def command(self, values, *, restore=False):
        """Return the decoded target only after checking all names, gains and lights."""
        desired = self.reference.copy()
        if not restore:
            desired[self.name] = Target(*values, self.goal.kp, self.goal.kd)
        command = Command(desired, bytes(2))
        previous = self.server.command
        self._send(Kind.COMMAND, command.pack())
        decoded = self.server.command
        if decoded is previous or decoded != command:
            raise ValueError("The mock rejected or changed the 16-axis command.")
        self.stats["frames"] += 1
        row = decoded.axes[self.name]
        self.stats["peakPosition"] = max(self.stats["peakPosition"],
                                         abs(row.position - self.reference[self.name].position))
        self.stats["peakVelocity"] = max(self.stats["peakVelocity"], abs(row.velocity))
        return row

    def sample(self, q, velocity, effort, *, finished=False, stopped=False):
        """Return a type 6 state on each simulation step and verify the final reference."""
        self.clock += 2
        if finished or stopped:
            self.command((), restore=True)
            self.stats.update(phase="stopped" if stopped else "finished", restored=True)
        rows = {n: Reading(float(q[i]), float(velocity[i]), float(effort[i]), 0, 0, 1)
                for i, n in enumerate(self.names)}
        state = stationary_state(self.clock)._replace(axes=rows)
        packet = self.server.poll(self.clock, state)
        if packet is None:
            raise ValueError("Missing loopback state.")
        self.peer.send(packet)
        frame = Frame.unpack(self.client.recv(2048))
        feedback = State.unpack(frame.payload)
        if frame.kind != Kind.STATE or feedback != state:
            raise ValueError("Loopback feedback mismatch.")
        self.feedback = feedback.axes
        self.stats["states"] += 1
        self.stats["peakSpeed"] = max(self.stats["peakSpeed"], abs(self.feedback[self.name].velocity))

    def close(self):
        """End the local session and close both sockets even on transport errors."""
        try:
            self._send(Kind.DISCONNECT)
        except OSError:
            pass
        finally:
            self.sockets.close()
