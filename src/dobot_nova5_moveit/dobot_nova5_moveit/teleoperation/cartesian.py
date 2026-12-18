"""Integrate base- or tool-aligned velocities at the measured TCP for V4 ServoP."""

import math

import mujoco as mj
import numpy as np

from .dashboard import SERVO_P_PERIOD
from .feedback import quaternion
from .guard import Interlock, MAX_ANGULAR, MAX_LINEAR, MotionStop, check_step, joint_limit


def rpy(rotation):
    """Return fixed-axis XYZ angles in degrees for a base-relative rotation."""
    x, y, z = rotation
    return np.degrees([math.atan2(z[1], z[2]), math.atan2(-z[0], math.hypot(z[1], z[2])),
                       math.atan2(y[0], x[0])])


def _rotation(quat):
    """Return the rotation matrix of a unit WXYZ quaternion."""
    matrix = np.empty(9)
    mj.mju_quat2Mat(matrix, np.asarray(quat))
    return matrix.reshape(3, 3)


def continuous_rpy(rotation, reference):
    """Choose the fixed-axis XYZ representation nearest the last wire angles.

    Args:
        rotation: Target 3x3 rotation matrix.
        reference: Previous ServoP angles or initial measured angles in degrees.

    Returns:
        Equivalent unwrapped angles in degrees, including at pitch ±90 degrees.
    """
    origin = np.asarray(reference)
    roll, pitch, yaw = rpy(rotation)
    if math.hypot(rotation[2, 1], rotation[2, 2]) < 1e-10:
        # Only roll - sign(pitch)*yaw is observable. Split its change evenly.
        sign = math.copysign(1., pitch)
        angle = math.degrees(math.atan2(-rotation[1, 2], rotation[1, 1]))
        delta = math.remainder(angle - (origin[0] - sign * origin[2]), 360.) / 2
        return origin + (delta, math.remainder(pitch - origin[1], 360.), -sign * delta)
    branches = np.array(((roll, pitch, yaw), (roll + 180., 180. - pitch, yaw + 180.)))
    offsets = (branches - origin + 180.) % 360. - 180.
    return origin + offsets[np.argmin(np.sum(offsets**2, axis=1))]


def servo_pose(frame, twist, previous, scale):
    """Compose a single tool-relative increment at the measured V4 flange.

    Args:
        frame: Latest controller sample in User 0 and Tool 0.
        twist: Tool XYZ velocity in m/s and body angular velocity in rad/s.
        previous: Last wire target (mm, degrees), or None on a new LB press.
        scale: Selected speed fraction including precision mode.

    Returns:
        Absolute V4 XYZ and fixed-axis RPY in millimetres and degrees.

    Raises:
        Interlock: On invalid feedback or excessive physical displacement.
    """
    if frame.tcp is None or frame.rpy_deg is None:
        raise Interlock("CHECK FRAME", detail=getattr(frame, "frame_issue", "") or "Missing V4 pose")
    if not 0 < scale <= 1 or len(twist) != 6 or not all(map(math.isfinite, twist)):
        raise Interlock("INVALID SPEED")
    current = quaternion(frame.rpy_deg)
    # The controller, not a model FK pose or a previous setpoint, anchors each
    # step. A delayed loop never integrates extra elapsed time to catch up.
    position = np.array(frame.tcp[:3]) + _rotation(current) @ np.asarray(twist[:3]) * SERVO_P_PERIOD
    orientation = current.copy()
    mj.mju_quatIntegrate(orientation, np.asarray(twist[3:], dtype=float), SERVO_P_PERIOD)
    angles = continuous_rpy(_rotation(orientation), frame.rpy_deg if previous is None else previous[3:])
    pose = tuple(round(float(v), 6) for v in (*np.multiply(position, 1000), *angles))
    _check_pose_step(frame, pose, previous, scale)
    return pose


def _check_pose_step(frame, pose, previous, scale):
    """Bound a wire target against the measurement and last accepted physical pose."""
    if len(pose) != 6 or not all(map(math.isfinite, pose)):
        raise Interlock("CHECK FRAME", detail="Non-finite ServoP pose")
    if not 0 < scale <= 1:
        raise Interlock("INVALID SPEED")

    # Validate the physical rotation after serialization, independent of wraps.
    goal = quaternion(pose[3:])
    actual = (*(v * 1000 for v in frame.tcp[:3]), *frame.rpy_deg)
    for origin in (actual, previous):
        if origin is None:
            continue
        # Match the finite-step tolerance used by the model, even at low speed.
        interval = SERVO_P_PERIOD * scale * 1.02
        reference = quaternion(origin[3:])
        if (math.dist(origin[:3], pose[:3]) > 1000 * MAX_LINEAR * interval + 1e-6
                or abs(reference @ goal) < math.cos((MAX_ANGULAR * interval + 1e-7) / 2)):
            raise Interlock("TCP STEP")


class ToolStream:
    """Screen a short tool step locally without supplying a joint solution to ServoP."""

    def __init__(self, arm):
        """Cache collision pairs for the fixed bare arm and floor."""
        self.arm = arm
        links = [arm.model.geom(f"{name}_collision").id
                 for name in ("base_link", "Link1", "Link2", "Link3", "Link4", "Link5", "Link6")]
        floor = arm.model.geom("floor").id
        # Neighbouring links share the joint housing. MuJoCo still checks
        # actual contacts in arm.pose, including pairs not screened here.
        self.clearance_pairs = [(floor, link) for link in links[1:]]
        self.clearance_pairs.extend((a, b) for i, a in enumerate(links) for b in links[i+2:])
        self.jacobian = np.empty((6, 6))

    def _check_geometry(self):
        """Check the bare-arm clearance at the measured or estimated configuration."""
        for a, b in self.clearance_pairs:
            distance = mj.mj_geomDistance(self.arm.model, self.arm.data, a, b, .010, None)
            if not distance >= .010:
                raise Interlock("COLLISION", detail=f"geom_pair={a},{b} clearance_mm={distance*1000:.3f}")

    def step(self, frame, twist, previous_pose, percent, scale, *, reference="TOOL", hold=False):
        """Bound a TCP velocity and validate its estimated one-period joint excursion.

        The local differential estimate is only for speed, range and collision
        checks. The controller selects the joints for the transmitted TCP pose.
        A hold requires zero operator input and a previously accepted target.
        Recheck the remaining distance to that exact target on every frame.

        Args:
            frame: Latest measured pose and joint feedback.
            twist: Linear and angular velocity at the TCP in m/s and rad/s.
            previous_pose: Last accepted wire target or None before motion.
            percent: Selected joint speed percentage.
            scale: Cartesian speed fraction including precision mode.
            reference: BASE for fixed axes or TOOL for flange axes.
            hold: Whether to repeat the last accepted target without integrating.

        Returns:
            Wire pose, predicted joint positions in radians, and bounded twist
            expressed in the input axes.
        """
        arm = self.arm
        arm.measure(frame, percent=percent, compare_tcp=False)
        self._check_geometry()
        # Use the same measured orientation for the estimate and the wire pose.
        if frame.rpy_deg is None:
            raise Interlock("CHECK FRAME", detail="Missing measured tool angles")
        orientation = quaternion(frame.rpy_deg)
        rotation = _rotation(orientation)
        velocity = np.asarray(twist, dtype=float)
        if velocity.shape != (6,) or not np.isfinite(velocity).all():
            raise Interlock("INVALID SPEED")
        if reference not in ("BASE", "TOOL"):
            raise Interlock("CHECK FRAME", detail="Unknown velocity reference")
        mj.mj_jacBody(arm.model, arm.data, self.jacobian[:3], self.jacobian[3:], arm.flange.id)
        if hold:
            if previous_pose is None or velocity.any():
                raise Interlock("INVALID HOLD")
            _check_pose_step(frame, previous_pose, None, scale)
            # The commanded increment is zero. Use the residual only for
            # checking the fixed target, never to integrate another movement.
            requested = np.empty(6)
            requested[:3] = np.asarray(previous_pose[:3]) / 1000 - frame.tcp[:3]
            mj.mju_subQuat(requested[3:], quaternion(previous_pose[3:]), orientation)
            requested[3:] = rotation @ requested[3:]
            requested /= SERVO_P_PERIOD
        elif reference == "BASE":
            requested = velocity
        else:
            requested = (velocity.reshape(2, 3) @ rotation.T).ravel()
        try:
            rates = np.linalg.lstsq(self.jacobian, requested, rcond=None)[0]
        except np.linalg.LinAlgError as exc:
            raise MotionStop("NO JOINT ESTIMATE") from exc
        # Permit achievable directions even at reduced rank. An unachievable
        # request has no usable estimate for checking joint speed or position.
        if not np.isfinite(rates).all() or not np.allclose(self.jacobian @ rates, requested, atol=1e-9):
            raise MotionStop("NO JOINT ESTIMATE")
        peak = float(np.max(np.abs(rates)))
        limit = joint_limit(percent)
        # A held pose cannot be scaled. Let check_step reject any excess
        # excursion instead of publishing a different target or prediction.
        factor = limit / peak if not hold and peak > limit else 1.
        bounded = tuple(velocity * factor)
        # Only change axes. Both velocities are at the TCP, so a pure rotation
        # must never add a translation about the base origin.
        local = (np.reshape(bounded, (2, 3)) @ rotation).ravel() if reference == "BASE" else bounded
        pose = previous_pose if hold else servo_pose(frame, local, previous_pose, scale)
        predicted = tuple(frame.position + rates * (factor * SERVO_P_PERIOD))
        # This estimate was never sent as a joint command. Never compare the
        # next encoder sample against it as if it were the controller's IK.
        check_step(frame.position, predicted, arm.limits, percent=percent, period=SERVO_P_PERIOD)
        arm.pose(predicted)
        self._check_geometry()
        return pose, predicted, bounded
