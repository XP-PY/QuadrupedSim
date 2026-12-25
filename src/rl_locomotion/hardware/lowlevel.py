"""Offline ZSM-1 01.00.00 packet layout inferred from the D1 Max RK server."""

from enum import IntEnum
from math import isfinite
from struct import Struct
from typing import Mapping, NamedTuple


class Kind(IntEnum):
    """Packet types used by the offline profile."""

    HANDSHAKE = 1
    ACK = 2
    HEARTBEAT = 3
    DISCONNECT = 4
    CONTROL_LOST = 5
    STATE = 6
    COMMAND = 7


class Ack(IntEnum):
    """Single-byte handshake outcomes."""

    OK = 0
    NOT_ENABLED = 1
    UNKNOWN_DEVICE = 2
    VERSION_MISMATCH = 3
    ALREADY_CONNECTED = 4
    GAIN_CONTROL_FAILED = 5


WIRE_NAMES = tuple(
    leg + axis for leg in ("fl", "fr", "bl", "br")
    for axis in ("1_hip_roll", "2_hip_pitch", "3_knee_pitch", "4_foot")
)
MAGIC = 0x5A534B4A
HANDSHAKE = Struct("<16s8s").pack(b"ZSM-1", b"01.00.00")
HEADER = Struct("<IBIHI")
MAX_PAYLOAD = 1200
_TARGET = Struct("<5d")
_PREFIX = Struct("<Q10d")
_READING = Struct("<5dB")
# Preserve both battery records as raw bytes. Use the server's *write* order.
_TAIL = Struct("<36sf2s")
_LENGTHS = {Kind.HANDSHAKE: 24, Kind.ACK: 1, Kind.STATE: 786, Kind.COMMAND: 642}


def _check_size(kind: Kind, size: int) -> None:
    """Check known lengths and leave unconfirmed control payloads opaque."""
    if size > MAX_PAYLOAD or size != _LENGTHS.get(kind, size):
        raise ValueError("Invalid low-level payload size.")


class Frame(NamedTuple):
    """One datagram with a wrapping millisecond timestamp."""

    kind: Kind
    seq: int
    timestamp_ms: int
    payload: bytes = b""

    def pack(self) -> bytes:
        """Encode a packed little-endian header without native alignment."""
        _check_size(Kind(self.kind), len(self.payload))
        if not 0 <= self.seq <= 0xFFFFFFFF or self.timestamp_ms < 0:
            raise ValueError("Invalid sequence number or timestamp.")
        return HEADER.pack(MAGIC, self.kind, self.seq, len(self.payload),
                           self.timestamp_ms & 0xFFFFFFFF) + self.payload

    @classmethod
    def unpack(cls, data: bytes) -> "Frame":
        """Reject unknown types, truncation, trailing bytes and oversized payloads."""
        if len(data) < HEADER.size:
            raise ValueError("Truncated low-level header.")
        magic, kind, seq, size, timestamp = HEADER.unpack_from(data)
        if magic != MAGIC or len(data) != HEADER.size + size:
            raise ValueError("Bad low-level magic or datagram length.")
        kind = Kind(kind)
        _check_size(kind, size)
        return cls(kind, seq, timestamp, data[HEADER.size:])


class Target(NamedTuple):
    """One joint in hardware coordinates, using rad, rad/s, N m and PD gains."""

    position: float
    velocity: float
    effort: float
    kp: float
    kd: float


class Reading(NamedTuple):
    """Joint feedback with a separate enable byte, not a ROS JointSensor code."""

    position: float
    velocity: float
    effort: float
    temperature: float
    voltage: float
    enabled: int


def _check_axes(axes: Mapping, lights: bytes, record: type) -> None:
    """Require complete named frames and finite values before reordering."""
    if len(axes) != 16 or set(axes) != set(WIRE_NAMES) or len(lights) != 2:
        raise ValueError("Expected all 16 ZSM-1 axes and two light bytes.")
    for axis in axes.values():
        if not isinstance(axis, record) or not all(map(isfinite, axis)):
            raise ValueError("Invalid joint record.")
        if isinstance(axis, Reading) and axis.enabled not in (0, 1):
            raise ValueError("Invalid joint enable flag.")


class Command(NamedTuple):
    """All 16 named targets and the two raw fill-light bytes."""

    axes: Mapping[str, Target]
    lights: bytes

    def pack(self) -> bytes:
        """Reorder by hardware name, never synthesizing missing targets."""
        _check_axes(self.axes, self.lights, Target)
        return b"".join(_TARGET.pack(*self.axes[n]) for n in WIRE_NAMES) + self.lights

    @classmethod
    def unpack(cls, payload: bytes) -> "Command":
        """Decode the complete command before exposing any targets."""
        _check_size(Kind.COMMAND, len(payload))
        axes = {n: Target(*values) for n, values in
                zip(WIRE_NAMES, _TARGET.iter_unpack(payload[:-2]), strict=True)}
        _check_axes(axes, payload[-2:], Target)
        return cls(axes, payload[-2:])


class State(NamedTuple):
    """Server-transmitted sample with raw clock, IMU channels and battery records."""

    stamp: int
    imu: tuple[float, ...]
    axes: Mapping[str, Reading]
    batteries: bytes
    illuminance: float
    lights: bytes

    def _validate(self) -> None:
        """Validate both the feedback rows and uninterpreted field sizes."""
        _check_axes(self.axes, self.lights, Reading)
        if (not 0 <= self.stamp < 2**64 or len(self.imu) != 10 or len(self.batteries) != 36
                or not all(map(isfinite, self.imu)) or not isfinite(self.illuminance)):
            raise ValueError("Invalid low-level state.")

    def pack(self) -> bytes:
        """Encode a mock state in the server's transmit order."""
        self._validate()
        rows = b"".join(_READING.pack(*self.axes[n]) for n in WIRE_NAMES)
        return (_PREFIX.pack(self.stamp, *self.imu) + rows
                + _TAIL.pack(self.batteries, self.illuminance, self.lights))

    @classmethod
    def unpack(cls, payload: bytes) -> "State":
        """Decode a received state without applying the panel's display transform."""
        _check_size(Kind.STATE, len(payload))
        stamp, *imu = _PREFIX.unpack_from(payload)
        rows = _READING.iter_unpack(payload[_PREFIX.size:-_TAIL.size])
        axes = {n: Reading(*values) for n, values in zip(WIRE_NAMES, rows, strict=True)}
        state = cls(stamp, tuple(imu), axes, *_TAIL.unpack_from(payload, len(payload) - _TAIL.size))
        state._validate()
        return state
