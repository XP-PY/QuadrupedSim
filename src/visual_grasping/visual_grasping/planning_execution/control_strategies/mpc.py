"""Model predictive path following with csnlp, CasADi and ADAM kinematics."""

import xml.etree.ElementTree as ET

import numpy as np


class ReplanRequired(RuntimeError):
    """The local controller needs a new reference from a measured stop."""

    def __init__(self, message, *, kind="reference"):
        """Identify the failure independently of its human-readable diagnostic."""
        super().__init__(message)
        self.kind = kind


def tcp_kinematics(description, names, flange_from_tcp):
    """Build a differentiable TCP transform using MoveIt's URDF and tool offset."""
    from adam.casadi import KinDynComputations
    import casadi as cs

    # ADAM expects explicit origins even for the URDF identity transform.
    robot = ET.fromstring(description)
    for tag in robot.findall("ros2_control"):
        robot.remove(tag)
    for joint in robot.findall("joint"):
        if joint.find("origin") is None:
            ET.SubElement(joint, "origin", xyz="0 0 0", rpy="0 0 0")
    dynamics = KinDynComputations(ET.tostring(robot, encoding="unicode"), names)
    flange = dynamics.forward_kinematics_fun("Link6")
    q = cs.SX.sym("joints", len(names))
    return cs.Function("tcp", [q], [flange(cs.DM.eye(4), q) @ flange_from_tcp])


class Reference:
    """Index a MoveIt or cuRobo joint path by its own time coordinate."""

    def __init__(self, trajectory, names, start):
        """Reorder the joint columns without retargeting or retiming the waypoints."""
        columns = [trajectory.joint_names.index(name) for name in names]
        times, states = [0.0], [np.asarray(start, dtype=float)]
        for point in trajectory.points:
            stamp = point.time_from_start
            t = stamp.sec + 1e-9 * stamp.nanosec
            q = np.asarray(point.positions)[columns]
            if t < times[-1] or not np.isfinite(q).all():
                raise ValueError("Invalid time or joint value on the MPC reference.")
            if t == times[-1]:
                if np.max(np.abs(q - states[-1])) > 0.001:
                    raise ValueError("Discontinuous MPC reference at a repeated timestamp.")
                continue
            times.append(t)
            states.append(q)
        if len(times) < 2:
            raise ReplanRequired("MPC reference has no timed motion.")
        self._initialize(times, states)

    @classmethod
    def from_samples(cls, states, dt):
        """Build a reference from uniformly spaced, validated optimizer output."""
        reference = cls.__new__(cls)
        reference._initialize(np.arange(len(states)) * dt, states)
        return reference

    def _initialize(self, times, states):
        """Create a CasADi interpolant for the path and its progress derivative."""
        import casadi as cs

        self.duration = float(times[-1])
        self.path = cs.interpolant("moveit_path", "linear", [times], np.ravel(states))


class PathMPC:
    """Optimize joint commands and virtual path speed in one time-varying MPC.

    The path coordinate is a state as in Faulwasser et al. (arXiv:1506.09084).
    Linearize the path and TCP pose over the shifted horizon for one convex QP.
    """

    def __init__(self, options, bounds, velocity, acceleration, reference, tcp):
        """Build one single-shooting problem for the current MoveIt segment.

        Args:
            options: MPFC weights, measured actuator response and timing settings.
            bounds: Lower and upper arm position limits in radians per row.
            velocity: Positive joint command speed limits in rad/s.
            acceleration: Positive command acceleration limits in rad/s².
            reference: Timed joint path for the current prediction window.
            tcp: Differentiable TCP transform, or None to track only a corrected joint path.
        """
        import casadi as cs
        from csnlp import Nlp
        from csnlp.wrappers import Mpc

        self.dt, self.n = options["step_s"], options["horizon"]
        self.lower, self.upper = np.asarray(bounds).T
        self.speed = np.asarray(velocity)
        self.dv = np.asarray(acceleration) * self.dt
        self.response = options["position_response"]
        self.reference = reference
        self.last = None
        self.count = len(self.speed)
        m = self.count
        self.path_limit = options["max_path_error_rad"]

        mpc = Mpc(Nlp(sym_type="SX"), prediction_horizon=self.n, shooting="single")
        mpc.state("q", m)
        mpc.state("s")
        u, _ = mpc.action("u", m, lb=-self.speed[:, None], ub=self.speed[:, None])
        rate, _ = mpc.action("rate", lb=0., ub=1.)
        # A position point specifies q + dt*u. The measured joint traverses only
        # a fraction of that interval before the next controller tick.
        step = self.dt * np.diag([self.response] * m + [1.])
        mpc.set_affine_dynamics(np.eye(m + 1), step)
        q, s = mpc.states["q"], mpc.states["s"]
        # Linearize at the previous horizon shifted forward one step, anchored
        # at the measured state. The live goal never deforms the MoveIt path.
        nominal_u = mpc.parameter("nominal_u", (m, self.n))
        nominal_rate = mpc.parameter("nominal_rate", (1, self.n))
        nominal_q = q[:, 0] + self.dt * self.response * cs.cumsum(nominal_u, 1)
        nominal_s = s[0] + self.dt * cs.cumsum(nominal_rate, 1)

        def affine(function, size):
            """Build a first-order CasADi model about a runtime expansion point."""
            z = cs.SX.sym("z", size)
            z0 = cs.SX.sym("z0", size)
            value = function(z0)
            return cs.Function("affine", [z, z0], [value + cs.jtimes(value, z0, z - z0)])

        segment = affine(reference.path, 1)
        self.joint_only = tcp is None
        pose = None if self.joint_only else affine(tcp, m)
        previous = mpc.parameter("previous", (m, 1))
        goal = mpc.parameter("goal", (3, 4))
        follow = mpc.parameter("follow")
        du = u - cs.horzcat(previous, u[:, :-1])
        dv = cs.repmat(self.dv, 1, self.n)
        commands = q[:, :-1] + self.dt * u
        mpc.constraint("slew_up", du, "<=", dv)
        mpc.constraint("slew_down", -du, "<=", dv)
        mpc.constraint("lower", commands, ">=", cs.repmat(self.lower, 1, self.n))
        mpc.constraint("upper", commands, "<=", cs.repmat(self.upper, 1, self.n))
        mpc.constraint("stop", u[:, -1], "==", 0.)
        # Nonnegative progress makes the terminal bound sufficient for the horizon.
        mpc.constraint("end", s[-1], "<=", reference.duration)
        path_error = q[:, 1:] - segment(s[:, 1:], nominal_s)
        mpc.constraint("path_upper", path_error, "<=", self.path_limit)
        mpc.constraint("path_lower", -path_error, "<=", self.path_limit)
        # Once the nominal path is exhausted, regulate the live TCP without
        # pulling back to the original end joint angles.
        loss = follow * options["path_weight"] * cs.sumsqr(path_error)
        loss -= options["progress_weight"] * cs.sum2(s[:, 1:] - s[0])
        loss += options["rate_weight"] * cs.sumsqr(rate)
        loss += options["smoothness"] * cs.sumsqr(du)
        if pose is not None:
            for k in range(1, self.n + 1):
                error = pose(q[:, k], nominal_q[:, k - 1])[:3, :] - goal
                loss += options["position_weight"] * cs.sumsqr(error[:, 3])
                loss += options["orientation_weight"] * cs.sumsqr(error[:, :3]) / 2
        mpc.minimize(loss)
        mpc.init_solver({"print_time": False, "error_on_fail": False}, solver="daqp", type="conic")
        self.problem = mpc

    def solve(self, measured, progress, goal, previous):
        """Solve from feedback and cache the shifted solution for the next tick.

        Args:
            measured: Current joint angles in model order, in radians.
            progress: Last executed path coordinate in nominal MoveIt seconds.
            goal: Latest planning-frame TCP transform, unused in joint-only mode.
            previous: Last applied velocity command, or measured speed on restart.

        Returns:
            Predicted states, position commands, velocities and path coordinates
            in time order. Only the first command may be executed.

        Raises:
            ValueError: A measured input is invalid.
            ReplanRequired: No usable solution remains inside the path corridor.
        """
        measured, previous, goal = map(np.asarray, (measured, previous, goal))
        if (measured.shape != (self.count,) or previous.shape != measured.shape
                or goal.shape != (4, 4) or not np.isfinite(goal).all()
                or not np.isfinite(measured).all() or not np.isfinite(previous).all()
                or not 0 <= progress <= self.reference.duration
                or np.any(measured < self.lower) or np.any(measured > self.upper)):
            raise ValueError("Invalid MPC state, progress or goal.")
        guess = self.last or dict(u=np.zeros((self.count, self.n)), rate=np.zeros((1, self.n)))
        params = dict(q_0=measured, s_0=progress, previous=previous, goal=goal[:3],
                      nominal_u=guess["u"], nominal_rate=guess["rate"],
                      follow=float(self.joint_only or progress < self.reference.duration))
        sol = self.problem.solve(pars=params, vals0=guess)
        if not sol.success:
            raise ReplanRequired(f"MPC optimization failed: {sol.status}.")
        vals = {key: np.array(val) for key, val in sol.vals.items()}
        speed = vals["u"].T
        q = np.vstack([measured, measured + self.dt * self.response * np.cumsum(speed, axis=0)])
        steps = progress + self.dt * np.cumsum(vals["rate"].ravel())
        commands = q[:-1] + self.dt * speed
        change = np.diff(np.vstack([previous, speed]), axis=0)
        if (not all(np.isfinite(v).all() for v in vals.values())
                or np.any(commands < self.lower) or np.any(commands > self.upper)
                or np.any(np.abs(speed) > self.speed + 1e-4)
                or np.any(np.abs(change) > self.dv + 1e-4)
                or np.max(np.abs(speed[-1])) > 1e-4
                or np.any(vals["rate"] < -1e-5) or np.any(vals["rate"] > 1 + 1e-5)
                or steps[-1] > self.reference.duration + 1e-5):
            raise ReplanRequired("MPC solution violates the control constraints.")
        steps = np.clip(steps, progress, self.reference.duration)
        nominal = np.asarray(self.reference.path(steps[None, :])).T
        if np.max(np.abs(q[1:] - nominal)) > self.path_limit:
            raise ReplanRequired("MPC prediction left the MoveIt path corridor.")
        self.last = {key: np.hstack([val[:, 1:], np.zeros_like(val[:, -1:])])
                     for key, val in vals.items()}
        # Snap only solver tolerance at the active terminal constraint.
        if self.reference.duration - steps[0] < 1e-5:
            steps[0] = self.reference.duration
        return q[1:], commands, speed, steps


def collision_samples(measured, predicted, resolution=0.01):
    """Densify each predicted joint segment including the current measured state."""
    path = np.vstack([measured, predicted])
    change = np.diff(path, axis=0)
    counts = np.maximum(1, np.ceil(np.max(np.abs(change), axis=1) / resolution).astype(int))
    segments = np.repeat(np.arange(len(counts)), counts)
    fraction = 1. - (np.cumsum(counts)[segments] - 1 - np.arange(len(segments))) / counts[segments]
    return np.vstack([measured, path[segments] + change[segments] * fraction[:, None]])
