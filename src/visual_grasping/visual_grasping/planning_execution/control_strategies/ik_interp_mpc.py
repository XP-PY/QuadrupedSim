"""Interpolate endpoint IK corrections along a MoveIt path and track it with joint MPC."""

import numpy as np
from scipy import sparse

from .mpc import ReplanRequired


class EndpointIK:
    """Solve the same local grasp branch for preflight probes and live corrections."""

    def __init__(self, options, bounds, end, tcp):
        """Anchor the local inverse at a nominal MoveIt endpoint in joint radians."""
        import casadi as cs

        self.end = np.asarray(end).ravel()
        self.limit = options["max_correction_rad"]
        self.lower, self.upper = np.asarray(bounds).T
        m = len(self.end)
        q = cs.SX.sym("q", m)
        transform = tcp(q)[:3, :]
        # Balance translation in meters and orientation columns in local IK.
        self.weights = np.array([.2, .2, .2, 1.])
        residual = cs.vec(transform @ cs.diag(self.weights))
        self.kinematics = cs.Function("endpoint_ik", [q], [residual, cs.jacobian(residual, q)])

    def endpoint_delta(self, goal):
        """Solve an independent projected endpoint without changing the current goal."""
        desired = (goal[:3] * self.weights).ravel(order="F")
        q = self.end.copy()
        for _ in range(12):
            pose, jac = self.kinematics(q)
            error = desired - np.asarray(pose).ravel()
            if np.linalg.norm(error) < 1e-5:
                if np.any(q < self.lower) or np.any(q > self.upper):
                    raise ReplanRequired("Corrected endpoint exceeds joint limits.", kind="endpoint_ik")
                return q - self.end
            j = np.asarray(jac)
            q += np.linalg.solve(j.T @ j + 1e-6 * np.eye(q.size), j.T @ error)
            if np.max(np.abs(q - self.end)) > self.limit:
                raise ReplanRequired("IK endpoint correction exceeds the local IK budget.", kind="endpoint_ik")
        raise ReplanRequired("IK endpoint correction did not converge.", kind="endpoint_ik")


class IKInterpolation(EndpointIK):
    """Blend a local endpoint correction along the nominal joint path."""

    def __init__(self, options, bounds, reference, tcp):
        """Prepare an interpolated trajectory without constructing a predictive controller."""
        super().__init__(options, bounds, reference.path(reference.duration), tcp)
        self.reference = reference
        self.correction = np.zeros_like(self.end)
        self.last_goal = None

    def retarget(self, goal):
        """Solve locally from the nominal endpoint without accumulating pose drift."""
        if self.last_goal is not None and np.array_equal(goal, self.last_goal):
            return
        self.correction = self.endpoint_delta(goal)
        self.last_goal = goal.copy()

    def path(self, times):
        """Blend the new endpoint into the original path by normalized path time."""
        times = np.atleast_1d(times)
        nominal = np.asarray(self.reference.path(times[None, :])).T
        return nominal + times[:, None] / self.reference.duration * self.correction


class IKInterpolationMPC(IKInterpolation):
    """Retarget the MoveIt endpoint first, then track the adjusted reference with OSQP."""

    def __init__(self, options, bounds, velocity, acceleration, reference, tcp):
        """Factor a fixed joint-space QP and prepare a local TCP inverse model.

        Args:
            options: Controller timing, smoothing and correction limits.
            bounds: Joint position bounds in radians, one pair per joint.
            velocity: Per-joint speed limits in rad/s.
            acceleration: Per-joint acceleration limits in rad/s².
            reference: Immutable MoveIt path indexed by time in seconds.
            tcp: Differentiable arm-base-to-TCP transform.
        """
        import osqp

        self.dt, self.n = options["step_s"], options["horizon"]
        super().__init__(options, bounds, reference, tcp)
        self.lag = options["progress_lag_rad"]
        m = len(self.end)
        self.last = None

        # Variables are velocities in time-major order. The original baseline
        # assumes ideal position response and corrects lag from measured joints.
        eye = sparse.eye(self.n * m)
        self.integral = self.dt * sparse.kron(np.tril(np.ones((self.n, self.n))), sparse.eye(m))
        change = eye - sparse.eye(self.n * m, k=-m)
        self.penalty = options["smoothness"] * change.T
        hessian = self.integral.T @ self.integral + self.penalty @ change
        constraints = sparse.vstack([eye, change, self.integral], format="csc")
        speed = np.tile(velocity, self.n)
        speed[-m:] = 0.
        dv = np.tile(np.asarray(acceleration) * self.dt, self.n)
        self.bounds = np.r_[speed, dv, np.tile((self.upper - self.lower) / 2, self.n)]
        self.solver = osqp.OSQP()
        self.solver.setup(P=sparse.triu(hessian, format="csc"), q=np.zeros(len(speed)),
                          A=constraints, l=-self.bounds, u=self.bounds, verbose=False,
                          eps_abs=1e-6, eps_rel=1e-5, max_iter=2000)

    def solve(self, measured, progress, goal, previous):
        """Track either one TCP pose or a timestamped sequence for now and each QP step."""
        future = goal.ndim == 3
        if future and goal.shape != (self.n + 1, 4, 4):
            raise ValueError("Expected the current TCP pose followed by one pose per MPC step.")
        self.retarget(goal[0] if future else goal)
        self.current = self.path(progress)[0]
        self.rate = float(np.clip(1 - np.max(np.abs(measured - self.current)) / self.lag, 0., 1.))
        times = np.minimum(self.reference.duration, progress + self.rate * self.dt * np.arange(1, self.n + 1))
        if future:
            offsets = np.stack([self.endpoint_delta(pose) for pose in goal[1:]])
            nominal = np.asarray(self.reference.path(times[None, :])).T
            target = nominal + times[:, None] / self.reference.duration * offsets
        else:
            target = self.path(times)
        errors = (target - measured).ravel()
        offset = np.zeros_like(errors)
        offset[:len(previous)] = previous
        center = np.r_[np.zeros_like(errors), offset, np.tile((self.upper + self.lower) / 2 - measured, self.n)]
        self.solver.update(q=-(self.integral.T @ errors + self.penalty @ offset),
                           l=center - self.bounds, u=center + self.bounds)
        result = self.solver.solve(raise_error=False)
        if result.info.status != "solved" or not np.isfinite(result.x).all():
            raise ReplanRequired(f"IK interpolation MPC failed: {result.info.status}.", kind="solver")
        speed = result.x.reshape(self.n, -1)
        states = measured + self.dt * np.cumsum(speed, axis=0)
        return states, states, speed, times
