"""Use the ChangingTek CTAG2F120D temporary motion area over Modbus RTU."""

from dataclasses import dataclass
from functools import lru_cache
import hashlib
import os
from pathlib import Path
from types import ModuleType


DROP_BIT = 0x1000
SPEED = 10
TORQUE = 25
RAMP = 60
SDK_SHA256 = "e14b4749db73ecdf717a579fc18a551ccb21effb50642c638268cfac0b61d4ed"


@lru_cache(maxsize=1)
def changingtek_sdk():
    """Load the reviewed vendor file without running its automatic motion demo."""
    path = Path(os.environ.get("CHANGINGTEK_SDK") or
                "assert/伺服步进使用资料-外发/sdk/changingtek_p_rtu_Servo.py")
    try:
        code = path.read_bytes()
    except FileNotFoundError as error:
        raise RuntimeError("Set CHANGINGTEK_SDK to the vendor changingtek_p_rtu_Servo.py file.") from error
    if hashlib.sha256(code).hexdigest() != SDK_SHA256:
        raise RuntimeError("Unexpected ChangingTek SDK version. Check the SHA-256 in gripper_rtu.py.")
    def report_trigger(message):
        """Translate the vendor trigger notification without changing process-wide stdout."""
        print("ChangingTek motion triggered.")

    sdk = ModuleType("changingtek_p_rtu_Servo")
    sdk.__file__ = str(path)
    sdk.print = report_trigger
    exec(compile(code, str(path), "exec"), sdk.__dict__)
    return sdk


class IncompleteFeedback(OSError):
    """Report a valid motor status followed by a failed register read."""


def signed(high, low):
    """Decode a signed high-word-first user position."""
    return ((high << 16 | low) ^ 0x80000000) - 0x80000000


@dataclass(frozen=True)
class Feedback:
    """One set of gripper observations in the device's user units.

    Attributes:
        status: Motor state bit field from 0x0401.
        alarm_a: First fault word.
        alarm_b: Second fault word.
        homing: Nonzero during a homing cycle.
        position: Signed mapped position, independent of physical jaw geometry.
        speed: Motor speed in device units.
        current: Motor current in device units.
    """

    status: int
    alarm_a: int
    alarm_b: int
    homing: int
    position: int
    speed: int
    current: int

    @property
    def drop_warning(self):
        """Report the raw drop bit for the empty-gripper test display."""
        return bool(self.alarm_b & DROP_BIT)

    def inhibit(self):
        """Return a reason to revoke control, or an empty string."""
        # Only this unloaded bench test treats the vendor's drop bit as advisory.
        if self.alarm_a or (self.alarm_b & ~DROP_BIT):
            return "alarm"
        if self.homing:
            return "homing"
        if not self.status & 0x8000:
            return "disabled"
        return ""


class GripperChannel:
    """Own one exclusive serial descriptor and expose only bounded test operations."""

    def __init__(self, port):
        """Open the specified local USB adapter with the vendor's default settings."""
        import serial

        sdk = changingtek_sdk()

        self.port = serial.Serial(port, 115200, timeout=.06, write_timeout=.06, exclusive=True)
        try:
            # MinimalModbus accepts an open Serial instance, preserving exclusive access.
            self.motor = sdk.MotorController(self.port, slave_id=1, baudrate=115200, timeout=.06)
            self.device = self.motor.instrument
        except Exception:
            self.port.close()
            raise

    def close(self):
        """Release the serial port without changing any register."""
        self.port.close()

    def read(self, address, count):
        """Read holding registers with RTU address, length and CRC validation."""
        return self.device.read_registers(address, count, functioncode=3)

    def feedback(self):
        """Start with the manual's exact status probe, then collect the remaining state."""
        status, = self.read(0x0401, 1)
        try:
            a, b = self.read(0x0402, 2)
            homing, = self.read(0x0411, 1)
            high, low, speed, current = self.read(0x0418, 4)
        except (OSError, ValueError) as error:
            raise IncompleteFeedback(f"Status 0x{status:04X}, incomplete feedback: {error}") from error
        return Feedback(status, a, b, homing, signed(high, low), speed, current)

    def verify_model(self):
        """Check the device identity even when an alarm prevents profile validation."""
        model = b"".join(word.to_bytes(2, "big") for word in self.read(0x0B00, 16))
        if model.rstrip(b"\x00 ") != b"CTAG2F120D":
            raise ValueError("Expected a CTAG2F120D on the selected serial port.")

    def clear_alarm(self):
        """Send one vendor alarm reset without enabling, homing or triggering motion."""
        self.motor._write_register(0x0110, 1)

    def limits(self):
        """Validate the absolute mapped position mode before using temporary targets."""
        self.verify_model()
        enable, profile = self.read(0x0100, 2)
        relative, = self.read(0x0116, 1)
        mapped, = self.read(0x0119, 1)
        high, low, high2, low2 = self.read(0x0504, 4)
        minimum, maximum = signed(high, low), signed(high2, low2)
        if (enable, profile, relative, mapped) != (1, 0, 0, 1) or maximum - minimum < 20:
            raise ValueError("Expected an enabled, absolute, mapped position profile with valid limits.")
        return minimum, maximum

    def move(self, target, speed):
        """Issue one absolute endpoint command with the vendor's automatic trigger."""
        # The vendor passes position_mm straight through in mapped device units.
        self.motor.temp_move(position_mm=target, speed_pct=speed, force_pct=TORQUE,
                             accel=RAMP, decel=RAMP, trigger=True)

    def stop(self):
        """Request immediate stop of a previously triggered move without retry."""
        # The SDK has no stop method. The vendor register table assigns 3 to immediate stop.
        self.device.write_register(changingtek_sdk().REG_MOTION_TRIGGER, 3, functioncode=6)
