"""Per-phase, constant-velocity target prediction for the IK interpolation controller."""

import numpy as np
from scipy.spatial.transform import Rotation


class TargetForecast:
    """Filter the tracked TCP in the arm base frame with OpenCV's Kalman filter."""

    def __init__(self, options):
        """Set measurement noise and acceleration noise in SI units for each axis."""
        import cv2

        self.filter = cv2.KalmanFilter(12, 6, 0, cv2.CV_64F)
        self.filter.measurementMatrix = np.eye(6, 12)
        noise = [options["position_std_m"]] * 3 + [options["rotation_std_rad"]] * 3
        self.filter.measurementNoiseCov = np.diag(np.square(noise))
        acc = [options["acceleration_std_m_s2"]] * 3 + [options["angular_acceleration_std_rad_s2"]] * 3
        self.acceleration_cov = np.diag(np.square(acc))
        self.reset_s = options["max_frame_age_s"]
        self.stamp_ns = None

    def observe(self, pose, stamp_ns):
        """Correct once per exposure, resetting velocity on discontinuities or long gaps."""
        dt = 0. if self.stamp_ns is None else (stamp_ns - self.stamp_ns) * 1e-9
        if self.stamp_ns is not None and dt == 0.:
            return
        self.stamp_ns = stamp_ns
        kf = self.filter
        if dt <= 0. or dt > self.reset_s:
            # Local coordinates avoid a rotation-vector jump when the tool points down.
            self.origin = pose.copy()
            kf.statePost = np.zeros((12, 1))
            cov = np.zeros((12, 12))
            cov[:6, :6] = kf.measurementNoiseCov
            cov[6:, 6:] = self.acceleration_cov * self.reset_s**2
            kf.errorCovPost = cov
            return
        relative = Rotation.from_matrix(pose[:3, :3] @ self.origin[:3, :3].T).as_rotvec()
        measurement = np.r_[pose[:3, 3] - self.origin[:3, 3], relative]
        kf.transitionMatrix = np.eye(12) + dt * np.eye(12, k=6)
        influence = np.vstack([np.eye(6) * dt**2 / 2, np.eye(6) * dt])
        kf.processNoiseCov = influence @ self.acceleration_cov @ influence.T
        kf.predict()
        kf.correct(measurement[:, None])

    def horizon(self, now_ns, dt, steps):
        """Return the current and next TCP transforms, accounting for capture latency."""
        age_s = max(0., (now_ns - self.stamp_ns) * 1e-9)
        times = age_s + np.arange(steps + 1) * dt
        state = self.filter.statePost.ravel()
        delta = state[:6] + times[:, None] * state[6:]
        poses = np.repeat(self.origin[None], steps + 1, axis=0)
        poses[:, :3, 3] += delta[:, :3]
        poses[:, :3, :3] = Rotation.from_rotvec(delta[:, 3:]).as_matrix() @ self.origin[:3, :3]
        return poses
