"""Integrate base- or tool-aligned velocities at the measured TCP for V4 ServoP."""

import math

import mujoco as mj
import numpy as np

from ..pose import continuous_rpy, rpy
from .dashboard import SERVO_P_PERIOD
from .feedback import quaternion
from .guard import Interlock, MotionStop, check_positions, joint_limit


def _rotation(quat):
    """Return the rotation matrix of a unit WXYZ quaternion."""
    matrix = np.empty(9)
    mj.mju_quat2Mat(matrix, np.asarray(quat))
    return matrix.reshape(3, 3)


def servo_pose(frame, twist, previous, scale):
    """Compose a single tool-relative increment at the measured V4 flange.

    Args:
        frame: Latest controller sample in User 0 and Tool 0.
        twist: Tool XYZ velocity in m/s and body angular velocity in rad/s.
        previous: Last wire target (mm, degrees), or None on a new LB press.
        scale: Selected speed fraction.

    Returns:
        Absolute V4 XYZ and fixed-axis RPY in millimetres and degrees.

    Raises:
        Interlock: On invalid feedback, velocity or target data.
    """
    if frame.tcp is None or frame.rpy_deg is None:
        raise Interlock("CHECK FRAME", detail=getattr(frame, "frame_issue", "") or "Missing V4 pose")
    if not 0 < scale <= 1 or len(twist) != 6 or not all(map(math.isfinite, twist)):
        raise Interlock("INVALID SPEED")
    if previous is not None and (len(previous) != 6 or not all(map(math.isfinite, previous))):
        raise Interlock("CHECK FRAME", detail="Invalid previous ServoP pose")
    current = quaternion(frame.rpy_deg)
    # The controller, not a model FK pose or a previous setpoint, anchors each
    # step. A delayed loop never integrates extra elapsed time to catch up.
    position = np.array(frame.tcp[:3]) + _rotation(current) @ np.asarray(twist[:3]) * SERVO_P_PERIOD
    orientation = current.copy()
    mj.mju_quatIntegrate(orientation, np.asarray(twist[3:], dtype=float), SERVO_P_PERIOD)
    angles = continuous_rpy(_rotation(orientation), frame.rpy_deg if previous is None else previous[3:])
    pose = tuple(round(float(v), 6) for v in (*np.multiply(position, 1000), *angles))
    if not all(map(math.isfinite, pose)):
        raise Interlock("CHECK FRAME", detail="Non-finite ServoP pose")
    return pose


class ToolStream:
    """Screen a short tool step locally without supplying a joint solution to ServoP."""

    def __init__(self, arm):
        """Reuse the flange Jacobian buffer across control cycles."""
        self.arm = arm
        self.jacobian = np.empty((6, 6))

    def step(self, frame, twist, previous_pose, percent, scale, *, reference="TOOL", hold=False):
        """Bound a TCP velocity and validate its estimated one-period joint excursion.

        The local differential estimate is only for speed, range and collision
        checks. The controller selects the joints for the transmitted TCP pose.
        A hold requires zero operator input and a previously accepted target.
        Use the remaining motion to estimate the joint configuration during a hold.

        Args:
            frame: Latest measured pose and joint feedback.
            twist: Linear and angular velocity at the TCP in m/s and rad/s.
            previous_pose: Last accepted wire target or None before motion.
            percent: Selected joint speed percentage.
            scale: Cartesian speed fraction.
            reference: BASE for fixed axes or TOOL for flange axes.
            hold: Whether to repeat the last accepted target without integrating.

        Returns:
            Wire pose, predicted joint positions in radians, and bounded twist
            expressed in the input axes.
        """
        arm = self.arm
        arm.measure(frame, percent=percent, compare_tcp=False)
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
            if (previous_pose is None or len(previous_pose) != 6 or velocity.any()
                    or not all(map(math.isfinite, previous_pose))):
                raise Interlock("INVALID HOLD")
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
        # A rank-deficient Jacobian can still yield a finite least-squares
        # estimate. Only the controller solves the commanded Cartesian pose.
        if not np.isfinite(rates).all():
            raise MotionStop("NO JOINT ESTIMATE")
        peak = float(np.max(np.abs(rates)))
        limit = joint_limit(percent)
        # Keep a held absolute target fixed. Scale only new input velocities.
        factor = limit / peak if not hold and peak > limit else 1.
        bounded = tuple(velocity * factor)
        # Only change axes. Both velocities are at the TCP, so a pure rotation
        # must never add a translation about the base origin.
        local = (np.reshape(bounded, (2, 3)) @ rotation).ravel() if reference == "BASE" else bounded
        pose = previous_pose if hold else servo_pose(frame, local, previous_pose, scale)
        predicted = tuple(frame.position + rates * (factor * SERVO_P_PERIOD))
        # This estimate was never sent as a joint command. Never compare the
        # next encoder sample against it as if it were the controller's IK.
        check_positions(predicted, arm.limits, measured=frame.position)
        arm.pose(predicted)
        return pose, predicted, bounded
