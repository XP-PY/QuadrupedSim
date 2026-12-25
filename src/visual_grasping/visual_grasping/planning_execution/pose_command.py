"""Absolute Tool 0 ServoP commands and a measured-state simulation adapter."""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from dobot_nova5_moveit.pose import continuous_rpy, rpy

from .control_strategies.mpc import ReplanRequired


def flange_command(tcp, flange_from_tcp, reference_deg):
    """Encode a base-frame TCP in meters as Dobot Tool 0 XYZ/RPY in mm and degrees."""
    flange = tcp @ np.linalg.inv(flange_from_tcp)
    angles = continuous_rpy(flange[:3, :3], reference_deg)
    values = np.r_[flange[:3, 3] * 1000., angles]
    if not np.isfinite(values).all():
        raise ValueError("Non-finite ServoP target.")
    return tuple(float(x) for x in np.round(values, 6))


def command_tcp(pose, flange_from_tcp):
    """Decode a Tool 0 pose and restore the calibrated tool offset exactly once."""
    if len(pose) != 6 or not np.isfinite(pose).all():
        raise ValueError("Expected a finite six-component ServoP pose.")
    flange = np.eye(4)
    flange[:3, :3] = Rotation.from_euler("xyz", pose[3:], degrees=True).as_matrix()
    flange[:3, 3] = np.asarray(pose[:3]) * .001
    return flange @ flange_from_tcp


class SimulationServoP:
    """Resolve absolute flange commands locally, without a network or hardware handle."""

    def __init__(self, tcp, flange_from_tcp, limits):
        """Prepare a bounded IK solver using the same calibrated TCP as the planner."""
        import casadi as cs

        self.tcp = tcp
        self.offset = flange_from_tcp
        self.bounds = np.asarray(limits).T
        self.reference_deg = None
        q = cs.SX.sym("q", len(limits))
        y = cs.vec(tcp(q)[:3, :])
        self.jac = cs.Function("pose_jacobian", [q], [cs.jacobian(y, q)])

    def command(self, target, measured):
        """Generate a Dashboard.move_pose-compatible tuple from the first MPC step."""
        reference = self.reference_deg
        if reference is None:
            flange = np.asarray(self.tcp(measured)) @ np.linalg.inv(self.offset)
            reference = rpy(flange[:3, :3])
        return flange_command(np.asarray(self.tcp(target)), self.offset, reference)

    def resolve(self, pose, measured):
        """Solve a single absolute pose from feedback, without the planned joint solution."""
        goal = command_tcp(pose, self.offset)

        def residual(q):
            """Compare the full TCP rotation and translation in column-major order."""
            return (np.asarray(self.tcp(q)) - goal)[:3].ravel(order="F")

        def jacobian(q):
            """Return the analytic derivative in the residual's component order."""
            return np.asarray(self.jac(q))

        result = least_squares(residual, np.clip(measured, *self.bounds), jac=jacobian,
                               bounds=self.bounds, gtol=1e-11, max_nfev=12)
        if not result.success or np.linalg.norm(result.fun) > 1e-6:
            raise ReplanRequired("Simulated ServoP could not resolve the commanded flange pose.", kind="command_ik")
        return result.x

    def checked_step(self, planned, measured):
        """Reject a branch change before the caller verifies the actual collision horizon."""
        pose = self.command(planned, measured)
        actual = self.resolve(pose, measured)
        if np.max(np.abs(actual - planned)) > 1e-4:
            raise ReplanRequired("Simulated ServoP left the planned joint branch.", kind="command_ik")
        self.reference_deg = pose[3:]
        return pose, actual
