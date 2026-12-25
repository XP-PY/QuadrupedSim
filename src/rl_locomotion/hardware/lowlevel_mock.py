"""Single-peer D1 low-level simulator with a loopback-only UDP transport."""

from select import select
from socket import AF_INET, SOCK_DGRAM, socket
from time import monotonic_ns

from .lowlevel import (
    Ack, Command, Frame, HANDSHAKE, HEADER, Kind, MAX_PAYLOAD, Reading, State, WIRE_NAMES,
)

LOOPBACK = "127.0.0.1"
STATE_INTERVAL_MS = 2
SESSION_TIMEOUT_MS = 300
COMMAND_TIMEOUT_MS = 500
Peer = tuple[str, int]


def stationary_state(stamp: int) -> State:
    """Build clearly synthetic, disabled feedback independent of command targets."""
    axes = {name: Reading(0, 0, 0, 0, 0, 0) for name in WIRE_NAMES}
    return State(stamp, (0.0,) * 10, axes, bytes(36), 0.0, bytes(2))


class MockServer:
    """Model the session using only local receive times and simulated grants."""

    def __init__(self, *, enabled: bool = True, grant: bool = True):
        """Initialize an idle endpoint without starting a timer or opening a socket."""
        self.enabled = enabled
        self.grant = grant
        self.peer: Peer | None = None
        self.command: Command | None = None
        self._last_rx = self._last_command = self._next_state = 0
        self._rx_seq = self._tx_seq = 0

    def _release(self) -> None:
        """Discard the owner and targets so a later session always starts empty."""
        self.peer = self.command = None
        self._rx_seq = self._tx_seq = 0

    def expire(self, now_ms: int) -> None:
        """Expire a silent peer or clear stale targets even if heartbeats continue."""
        if self.peer is not None and now_ms - self._last_rx > SESSION_TIMEOUT_MS:
            self._release()
        elif self.command is not None and now_ms - self._last_command > COMMAND_TIMEOUT_MS:
            self.command = None

    def _handshake(self, payload: bytes, peer: Peer, now_ms: int) -> Ack:
        """Check this exact firmware profile and model an immediate grant or denial."""
        if not self.enabled:
            return Ack.NOT_ENABLED
        if payload[:16] != HANDSHAKE[:16]:
            return Ack.UNKNOWN_DEVICE
        if payload[16:] != HANDSHAKE[16:]:
            return Ack.VERSION_MISMATCH
        if self.peer is not None:
            return Ack.ALREADY_CONNECTED
        if not self.grant:
            return Ack.GAIN_CONTROL_FAILED
        self.peer = peer
        self._last_rx = now_ms
        self._next_state = now_ms + STATE_INTERVAL_MS
        return Ack.OK

    def receive(self, data: bytes, peer: Peer, now_ms: int) -> bytes | None:
        """Process one datagram and return an ACK only for a framed handshake.

        Invalid packets cannot update the receive timer or consume sequence numbers.
        Heartbeat and disconnect use empty payloads in this offline profile.
        """
        self.expire(now_ms)
        try:
            frame = Frame.unpack(data)
            if frame.kind == Kind.HANDSHAKE:
                status = self._handshake(frame.payload, peer, now_ms)
                return Frame(Kind.ACK, frame.seq, now_ms, bytes([status])).pack()
            delta = (frame.seq - self._rx_seq) & 0xFFFFFFFF
            if self.peer != peer or not 0 < delta < 0x80000000:
                return None
            if frame.kind == Kind.COMMAND:
                self.command = Command.unpack(frame.payload)
                self._last_command = now_ms
            elif frame.kind == Kind.DISCONNECT and not frame.payload:
                self._release()
                return None
            elif frame.kind != Kind.HEARTBEAT or frame.payload:
                return None
            self._rx_seq = frame.seq
            self._last_rx = now_ms
        except ValueError:
            return None
        return None

    def poll(self, now_ms: int, state: State | None = None) -> bytes | None:
        """Return at most one due state, skipping missed periods without catch-up."""
        self.expire(now_ms)
        if self.peer is None or now_ms < self._next_state:
            return None
        payload = (state if state is not None else stationary_state(now_ms)).pack()
        self._next_state = now_ms + STATE_INTERVAL_MS
        self._tx_seq = (self._tx_seq + 1) & 0xFFFFFFFF
        return Frame(Kind.STATE, self._tx_seq, now_ms, payload).pack()

    def wait_seconds(self, now_ns: int) -> float:
        """Wait only until the next state deadline, accounting for processing time."""
        if self.peer is None:
            return 0.5
        return max(0, self._next_state * 1_000_000 - now_ns) / 1_000_000_000

    def revoke(self, now_ms: int) -> bytes | None:
        """Simulate losing ownership, returning a mock notification for the old peer."""
        self.expire(now_ms)
        if self.peer is None:
            return None
        notice = Frame(Kind.CONTROL_LOST, (self._tx_seq + 1) & 0xFFFFFFFF, now_ms)
        self._release()
        return notice.pack()


def loopback_socket() -> socket:
    """Bind an IPv4 datagram socket to an OS-selected local port."""
    sock = socket(AF_INET, SOCK_DGRAM)
    sock.bind((LOOPBACK, 0))
    return sock


def serve_once(sock: socket, server: MockServer, *, now_ms: int | None = None,
               state: State | None = None) -> None:
    """Handle at most one local input and send due feedback only to a local peer.

    Supply a logical time for deterministic checks or use a local monotonic clock.
    """
    if sock.getsockname()[0] != LOOPBACK:
        raise ValueError("The mock server requires a loopback socket.")
    wait = 0 if now_ms is not None else server.wait_seconds(monotonic_ns())
    readable, _, _ = select([sock], [], [], wait)
    if now_ms is None:
        now_ms = monotonic_ns() // 1_000_000
    if readable:
        # Read an extra byte so truncation cannot hide an oversized datagram.
        data, peer = sock.recvfrom(HEADER.size + MAX_PAYLOAD + 1)
        if peer[0] == LOOPBACK:
            reply = server.receive(data, peer, now_ms)
            if reply:
                sock.sendto(reply, peer)
    outgoing = server.poll(now_ms, state)
    if outgoing and server.peer and server.peer[0] == LOOPBACK:
        sock.sendto(outgoing, server.peer)
