"""Decode the receive-only Dobot V4 state stream without any control interfaces."""

from dataclasses import dataclass
import math
import socket
import time

import numpy as np

from .sdk import official_sdk

PORT = 30004
SIZE = 1440
MAGIC = 0x0123456789ABCDEF
# V4.6 byte 1420. Emergency, protective, system and user stops are active low.
STOP_SIGNAL_MASK = (1 << 0) | (1 << 1) | (1 << 5) | (1 << 6)
STALE_S = 0.25
MODES = {
    1: "Initializing", 2: "Brake open", 3: "Power off", 4: "Disabled",
    5: "Enabled / idle", 6: "Backdrive", 7: "Running", 8: "Jogging",
    9: "Error", 10: "Paused", 11: "Collision",
}


@dataclass(frozen=True)
class Feedback:
    """One validated controller sample with device and host times kept separate.

    Attributes:
        received_ns: Host system time just after the TCP read, in nanoseconds.
        device_ms: Controller timestamp in milliseconds, independent of host time.
        mode: Controller RobotMode code.
        position: Measured J1 through J6 in radians, without angle wrapping.
        velocity: Measured J1 through J6 velocities in radians per second.
        user: Active controller user frame number.
        tool: Active controller tool frame number.
        tcp: Base-relative position in meters and XYZW orientation derived from
            ToolVectorActual, or None without a valid bare-flange measurement.
        enabled: Whether the controller reports the joint drives enabled.
        error: Active controller error flag.
        collision: Active controller collision flag.
        paused: Controller motion queue pause flag.
        unloaded: Whether the controller reports zero payload mass and center offsets.
        rpy_deg: Raw ToolVectorActual angles in degrees for checking the ServoP
            Euler branch, or None without valid bare-flange data.
        frame_issue: Diagnostic for a failed V4 frame check, empty when valid.
        inactive: Valid drive and error flags with no running, queued, jog or drag activity.
        safety_stops_released: Whether all four V4 stop signals report inactive.
            This status is diagnostic and cannot establish workspace safety.
        digital_inputs: V4 input bits with DI1 at bit zero.
        digital_outputs: V4 output bits with DO1 at bit zero.
        payload: Reported mass in kg and flange-frame XYZ offsets in mm.
        expected_payload: Selected mass and center, or None for bare-arm operation.
    """

    received_ns: int
    device_ms: int
    mode: int
    position: tuple[float, ...]
    velocity: tuple[float, ...]
    user: int
    tool: int
    tcp: tuple[float, ...] | None
    enabled: bool
    error: bool
    collision: bool
    paused: bool
    unloaded: bool
    rpy_deg: tuple[float, ...] | None = None
    frame_issue: str = ""
    inactive: bool = False
    safety_stops_released: bool = False
    digital_inputs: int = 0
    digital_outputs: int = 0
    payload: tuple[float, ...] = ()
    expected_payload: tuple[float, ...] | None = None


def quaternion(angles):
    """Convert fixed-axis XYZ angles in degrees to a WXYZ unit quaternion."""
    # Compose Rz * Ry * Rx without a MuJoCo dependency in the ROS feedback node.
    roll, pitch, yaw = (math.radians(angle) / 2 for angle in angles)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array((cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy,
                     cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy))


def decode(packet, received_ns):
    """Decode a complete little-endian V4 feedback record.

    Args:
        packet: Exactly one TCP record, aligned to its length field.
        received_ns: Time of arrival on the receiving host.

    Returns:
        Feedback containing measured values only.

    Raises:
        ValueError: On an invalid header, missing timestamp or invalid joint data.
    """
    if len(packet) != SIZE:
        raise ValueError("Unexpected Dobot V4 feedback length.")
    record = np.frombuffer(packet, dtype=official_sdk().MyType, count=1)[0]
    if record["len"] != SIZE or int(record["TestValue"]) != MAGIC:
        raise ValueError("Unexpected Dobot V4 feedback header.")
    stamp = int(record["TimeStamp"])
    angles = tuple(record["QActual"])
    speeds = tuple(record["QDActual"])
    if (not stamp or not all(math.isfinite(x) for x in angles + speeds)
            or any(abs(x) > 360.1 for x in angles)):
        raise ValueError("Invalid Nova 5 joint sample or timestamp.")
    user, tool = int(record["User"]), int(record["Tool"])
    tcp = rpy_deg = None
    xyz = record["ToolVectorActual"][:3]
    angles_deg = record["ToolVectorActual"][3:]
    issue = ""
    if user or tool:
        issue = f"User={user} Tool={tool}"
    elif any(record["UserValue[6]"]) or any(record["ToolValue[6]"]):
        issue = "Nonzero User or Tool offset"
    elif not all(map(math.isfinite, xyz)):
        issue = "Invalid ToolVectorActual position"
    elif not all(map(math.isfinite, angles_deg)):
        issue = "Invalid ToolVectorActual angles"
    else:
        # Keep the ROS pose, FK check and ServoP reference on the same measurement.
        rpy_deg = tuple(angles_deg)
        w, x, y, z = quaternion(rpy_deg)
        tcp = (*(v / 1000. for v in xyz), x, y, z, w)
    payload = tuple(float(record[key]) for key in ("Load", "CenterX", "CenterY", "CenterZ"))
    inactive = (record["EnableStatus"] in (0, 1) and record["ErrorStatus"] in (0, 1)
                and not any(record[key] for key in ("RunQueuedCmd", "RunningStatus", "DragStatus", "JogStatusCR")))
    return Feedback(received_ns, stamp, int(record["RobotMode"]), tuple(map(math.radians, angles)),
                    tuple(map(math.radians, speeds)), user, tool, tcp,
                    bool(record["EnableStatus"] == 1), bool(record["ErrorStatus"]),
                    bool(record["CollisionState"]), bool(record["PauseCmdFlag"]),
                    not any(payload), rpy_deg, issue, inactive, payload=payload,
                    safety_stops_released=(int(record["SafetyState"]) & STOP_SIGNAL_MASK) == STOP_SIGNAL_MASK,
                    digital_inputs=int(record["DigitalInputs"]), digital_outputs=int(record["DigitalOutputs"]))


def samples(connection):
    """Yield the latest complete sample from each read on a connected feedback socket.

    The caller owns the socket. Discard queued older records, keep partial records
    across reads, and close the session on framing errors or stalled device time.

    Raises:
        OSError: On disconnection, timeout or a non-advancing controller clock.
        ValueError: On a malformed record.
    """
    pending = b""
    last_stamp = 0
    last_update = time.monotonic()
    while True:
        chunk = connection.recv(SIZE * 32)
        received_ns = time.time_ns()
        now = time.monotonic()
        if not chunk:
            raise ConnectionError("Controller closed the feedback stream.")
        if now - last_update > STALE_S:
            raise TimeoutError("Controller feedback stopped advancing.")
        pending += chunk
        end = len(pending) // SIZE * SIZE
        if not end:
            continue
        frame = decode(pending[end - SIZE:end], received_ns)
        pending = pending[end:]
        if frame.device_ms < last_stamp:
            raise ConnectionError("Controller clock moved backwards.")
        if frame.device_ms > last_stamp:
            last_update = now
            last_stamp = frame.device_ms
            yield frame


def read_feedback(address):
    """Receive V4 state records until stopped or disconnected, closing on exit."""
    with socket.create_connection((address, PORT), timeout=2.) as connection:
        connection.settimeout(STALE_S)
        yield from samples(connection)
