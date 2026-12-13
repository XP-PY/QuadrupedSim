"""Model range errors and the acquisition times of a simulated Airy sweep."""

from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


class Acquisition:
    """Group rays by acquisition pose and perturb hits reproducibly per sensor."""

    def __init__(self, settings, scan_hz, frames):
        """Validate the measurement model and seed independent streams in sensor order."""
        if not isinstance(settings, dict):
            raise ValueError("acquisition must be a mapping.")
        seed_value = settings.get("seed", 0)
        if type(seed_value) is not int or seed_value < 0:
            raise ValueError("seed must be a nonnegative integer.")
        self.sigma = float(settings.get("range_std_m", 0.0))
        self.dropout = float(settings.get("drop_probability", 0.0))
        self.duration = float(settings.get("sweep_duration_s", 0.0))
        self.delay = float(settings.get("rear_advance_s", 0.0))
        self.steps = settings.get("sweep_steps", 30)
        if not 0 <= self.sigma < np.inf or not 0 <= self.dropout < 1:
            raise ValueError("Require finite range_std_m >= 0 and 0 <= drop_probability < 1.")
        if not (self.duration >= 0 and self.delay >= 0 and self.duration + self.delay <= 1 / scan_hz):
            raise ValueError("Sweep duration and rear advance must fit together within one scan period.")
        if type(self.steps) is not int or not 2 <= self.steps <= 900:
            raise ValueError("sweep_steps must be an integer from 2 to 900.")
        if self.delay and "rslidar_tail" not in frames:
            raise ValueError("rear_advance_s requires rslidar_tail.")
        seed = np.random.SeedSequence(seed_value)
        self.rng = dict(zip(frames, map(np.random.default_rng, seed.spawn(len(frames)))))
        self.timed = bool(self.duration or self.delay)
        self.history = deque()

    def batches(self, rays, chunks):
        """Partition the 96-by-900 pattern into time groups for parallel ray tracing."""
        if not self.duration:
            return [[(0.0, part)] for part in np.array_split(rays, chunks)]
        # The template is channel-major. Approximate equal-time azimuth sectors
        # instead of treating consecutive entries as consecutive firings.
        pattern = rays.reshape(96, 900, 3)
        sectors = np.array_split(pattern, self.steps, axis=1)
        times = np.linspace(-self.duration, 0.0, self.steps)
        return [[(times[i], sectors[i].reshape(-1, 3)) for i in group]
                for group in np.array_split(np.arange(self.steps), min(self.steps, chunks))]

    def remember(self, time_s, pose):
        """Retain a rolling history of manual base poses in MuJoCo XYZ/WXYZ order."""
        if self.history and time_s == self.history[-1][0]:
            self.history.pop()
        self.history.append((time_s, pose.copy()))
        while len(self.history) > 2 and self.history[1][0] < time_s - self.duration - self.delay:
            self.history.popleft()

    def manual_poses(self, samples):
        """Interpolate past manual poses without advancing the motion controller."""
        times, poses = zip(*self.history)
        if len(times) == 1:
            return np.repeat(poses, len(samples), axis=0)
        poses = np.asarray(poses)
        query = np.clip(samples, times[0], times[-1])
        xyz = np.column_stack([np.interp(query, times, axis) for axis in poses[:, :3].T])
        rotations = Slerp(times, Rotation.from_quat(poses[:, 3:], scalar_first=True))
        return np.column_stack((xyz, rotations(query).as_quat(scalar_first=True)))

    def measure(self, frame, points, limits):
        """Perturb sensor-frame ranges, drop hits and keep any time column aligned."""
        if not (self.sigma or self.dropout):
            return points
        rng = self.rng[frame]
        if self.sigma:
            radius = np.linalg.norm(points[:, :3], axis=1)
            measured = radius + rng.normal(0.0, self.sigma, len(points))
            valid = (radius > 0) & (measured >= limits[0]) & (measured <= limits[1])
            points = points[valid]
            points[:, :3] *= (measured[valid] / radius[valid])[:, None]
        if self.dropout:
            points = points[rng.random(len(points)) >= self.dropout]
        return points
