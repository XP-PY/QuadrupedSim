"""Model range errors and the acquisition times of a simulated Airy sweep."""

from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


CHANNELS = 96
COLUMNS = 900
PROFILES = ("default", "clean", "noise", "dropout", "timing", "motion")


def firing_order(rays):
    """Convert the channel-major Airy template to consecutive azimuth columns."""
    pattern = rays.reshape(CHANNELS, COLUMNS, 3)
    return pattern.transpose(1, 0, 2).reshape(-1, 3)


class Acquisition:
    """Model a rotating Airy scan independently of the downstream estimator."""

    def __init__(self, settings, scan_hz, frames, profile="default"):
        """Validate sensor settings and select effects for a controlled comparison.

        Args:
            settings: Acquisition parameters from the LiDAR configuration.
            scan_hz: Positive scan rate in Hz.
            frames: Sensor frame names used to allocate independent random streams.
            profile: All configured effects by default, or a single experiment.
        """
        if not isinstance(settings, dict):
            raise ValueError("acquisition must be a mapping.")
        if profile not in PROFILES:
            raise ValueError(f"Unknown acquisition profile: {profile}")
        seed = settings.get("seed", 0)
        if type(seed) is not int or seed < 0:
            raise ValueError("seed must be a nonnegative integer.")
        if not 0 < scan_hz < np.inf:
            raise ValueError("scan_hz must be finite and positive.")
        self.sigma = float(settings.get("range_std_m", 0.0))
        self.relative_sigma = float(settings.get("range_std_per_m", 0.0))
        self.dropout = float(settings.get("drop_probability", 0.0))
        self.block_dropout = float(settings.get("block_drop_probability", 0.0))
        self.block_columns = settings.get("block_columns", 1)
        self.duration = float(settings.get("sweep_duration_s", 0.0))
        self.delay = float(settings.get("rear_advance_s", 0.0))
        self.steps = settings.get("sweep_steps", 30)
        distortion = settings.get("motion_distortion", True)
        if not (0 <= self.sigma < np.inf and 0 <= self.relative_sigma < np.inf):
            raise ValueError("Range noise coefficients must be finite and nonnegative.")
        if not (0 <= self.dropout <= 1 and 0 <= self.block_dropout <= 1):
            raise ValueError("Drop probabilities must be between zero and one.")
        if type(self.block_columns) is not int or not 1 <= self.block_columns <= COLUMNS:
            raise ValueError(f"block_columns must be an integer from 1 to {COLUMNS}.")
        if not (0 <= self.duration <= 1 / scan_hz and 0 <= self.delay < 1 / scan_hz):
            raise ValueError("Sweep duration and rear advance must each fit within a scan period.")
        if type(self.steps) is not int or not 2 <= self.steps <= COLUMNS:
            raise ValueError(f"sweep_steps must be an integer from 2 to {COLUMNS}.")
        if type(distortion) is not bool:
            raise ValueError("motion_distortion must be a boolean.")
        if self.delay and "rslidar_tail" not in frames:
            raise ValueError("rear_advance_s requires rslidar_tail.")

        if profile not in ("default", "noise"):
            self.sigma = self.relative_sigma = 0.0
        if profile not in ("default", "dropout"):
            self.dropout = self.block_dropout = 0.0
        if profile not in ("default", "timing", "motion"):
            self.duration = self.delay = 0.0
        self.timed = bool(self.duration or self.delay)
        self.distort = self.timed and distortion and profile != "timing"
        self.column_times = np.linspace(-self.duration, 0.0, COLUMNS)
        self.history = deque()
        self.rng = {}
        # Keep noise, individual losses and block losses independent, even
        # when the number of valid hits or the worker count changes.
        for frame, stream in zip(sorted(frames), np.random.SeedSequence(seed).spawn(len(frames))):
            self.rng[frame] = tuple(map(np.random.default_rng, stream.spawn(3)))

    def advance(self, frame):
        """Return the sensor's sweep end lead over the common header, in seconds."""
        return self.delay if frame == "rslidar_tail" else 0.0

    def batches(self, rays, chunks):
        """Group consecutive columns by midpoint pose without quantizing point times."""
        if not self.distort or not self.duration:
            return [[(0.0, part)] for part in np.array_split(rays, chunks)]
        sectors = []
        for columns in np.array_split(np.arange(COLUMNS), self.steps):
            first, last = columns[0], columns[-1]
            center = (self.column_times[first] + self.column_times[last]) / 2
            sectors.append((center, rays[first * CHANNELS:(last + 1) * CHANNELS]))
        return [[sectors[i] for i in group]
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

    def measure(self, frame, rays, ranges, limits):
        """Convert hits to sensor coordinates, keeping firing times aligned after losses.

        Args:
            frame: Name of the sensor that acquired this sweep.
            rays: Unit directions in firing order, shaped (900 * 96, 3).
            ranges: One distance per ray in meters, with negative values for misses.
            limits: Inclusive minimum and maximum return distances in meters.

        Returns:
            XYZ points with optional signed seconds relative to the common stamp.
        """
        low, high = limits
        valid = (ranges > 0) & (ranges >= low) & (ranges <= high)
        noise, drop, block = self.rng[frame]
        if self.dropout:
            valid &= drop.random(len(ranges)) >= self.dropout
        if self.block_dropout:
            blocks = (COLUMNS + self.block_columns - 1) // self.block_columns
            keep = block.random(blocks) >= self.block_dropout
            valid &= np.repeat(keep, self.block_columns * CHANNELS)[:len(ranges)]
        if self.sigma or self.relative_sigma:
            sigma = np.hypot(self.sigma, self.relative_sigma * ranges)
            ranges = ranges + sigma * noise.standard_normal(len(ranges))
            valid &= (ranges > 0) & (ranges >= low) & (ranges <= high)
        indices = np.flatnonzero(valid)
        xyz = rays[indices] * ranges[indices, None]
        if not self.timed:
            return xyz
        times = self.column_times[indices // CHANNELS] - self.advance(frame)
        return np.column_stack((xyz, times))
