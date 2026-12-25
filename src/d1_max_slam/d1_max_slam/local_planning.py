"""Clock, input and trajectory contracts shared by local planning adapters."""

from dataclasses import dataclass
import math
from pathlib import Path

from d1_max_slam.global_planning import Pose, checked_pose
from d1_max_slam.lidar_extrinsics import LIDAR_FRAMES, load_extrinsics


@dataclass(frozen=True)
class LocalConfig:
    """Settings independent of a planner's internal trajectory representation.

    Attributes:
        map_frame: Common frame of global waypoints, body poses and local paths.
        base_frame: Robot frame whose origin follows the reference path.
        use_sim_time: Whether to follow the existing ROS clock.
        cloud_source: Registered map points or raw front LiDAR returns.
        extrinsics: File containing the front sensor mount relative to the base.
        pose_max_age_s: Maximum age of a live pose in seconds.
        cloud_max_age_s: Maximum age of a scan with a matching transform in seconds.
        planning_timeout_s: Maximum time in seconds to wait for a first trajectory.
        goal_tolerance_m: Distance in meters from the measured base to the goal.
        sample_period_s: Maximum spacing in seconds between trajectory samples.
    """

    map_frame: str
    base_frame: str
    use_sim_time: bool
    cloud_source: str
    extrinsics: Path
    pose_max_age_s: float
    cloud_max_age_s: float
    planning_timeout_s: float
    goal_tolerance_m: float
    sample_period_s: float


def local_config(profile, experiment) -> LocalConfig:
    """Resolve the selected point source and validate time, frame and mount settings."""
    if profile.get("task") != "local_planning":
        raise ValueError("Set task to local_planning.")
    frame, base = profile.get("map_frame", "map"), profile.get("base_frame", "base_link")
    if (any(not isinstance(f, str) or not f or f.startswith("/") or any(c.isspace() for c in f)
            for f in (frame, base)) or frame == base or frame in LIDAR_FRAMES.values()):
        raise ValueError("Set distinct map and base frame names without whitespace or leading slashes.")
    clock = profile.get("use_sim_time", False)
    source = profile.get("cloud_source")
    if not isinstance(clock, bool) or source not in ("registered", "front"):
        raise ValueError("Set a boolean use_sim_time and select registered or front for cloud_source.")
    name = profile.get("lidar_extrinsics")
    if not isinstance(name, str) or not name.strip():
        raise ValueError("Set lidar_extrinsics to a D1 Max calibration file.")
    path = (Path(experiment).parent / Path(name).expanduser()).resolve()
    load_extrinsics(path, base)
    limits = {}
    for key in ("pose_max_age_s", "cloud_max_age_s", "planning_timeout_s", "goal_tolerance_m", "sample_period_s"):
        value = profile.get(key)
        if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"Set {key} to a finite positive number.")
        limits[key] = float(value)
    return LocalConfig(frame, base, clock, source, path, **limits)


@dataclass(frozen=True)
class Trajectory:
    """A time-parameterized base path sampled in the planning frame.

    Attributes:
        start_ns: Native start time in ROS nanoseconds.
        offsets_ns: Strictly increasing nanosecond offsets from the start.
        poses: Base poses at the offsets in map XYZ meters and quaternion XYZW.
    """

    start_ns: int
    offsets_ns: tuple[int, ...]
    poses: tuple[Pose, ...]

    def __post_init__(self):
        """Reject invalid times, malformed poses and dimension mismatches."""
        if (self.start_ns < 0 or len(self.poses) != len(self.offsets_ns) or len(self.poses) < 2
                or self.offsets_ns[0] != 0 or any(b <= a for a, b in zip(self.offsets_ns, self.offsets_ns[1:]))):
            raise ValueError("Expected at least two poses with increasing times starting at zero.")
        for pose in self.poses:
            checked_pose(pose)

    def valid_at(self, now_ns):
        """Check the native time interval without extending it on late delivery."""
        return self.start_ns <= now_ns < self.start_ns + self.offsets_ns[-1]


def fresh(stamp_ns, now_ns, max_age_s):
    """Reject missing, future, expired and TF's special latest-time stamps."""
    return stamp_ns is not None and 0 < stamp_ns <= now_ns <= stamp_ns + round(max_age_s * 1e9)


class LocalSession:
    """Gate route dispatch on independent global planning and localization streams."""

    def __init__(self, config):
        """Start without a route or any valid sensor measurements."""
        self.config = config
        self.tracking = False
        self.succeeded = False
        self.route = ()
        self.pose = None
        self.pose_ns = self.cloud_ns = None

    def set_route(self, frame, poses):
        """Replace the entire route, withdrawing the old one even on an invalid frame."""
        self.route = ()
        if frame != self.config.map_frame:
            raise ValueError("Global path must use the local planning map frame.")
        self.route = tuple(checked_pose(pose) for pose in poses)

    def set_global_status(self, status):
        """Require both a successful global plan and its nonempty route."""
        self.succeeded = status == "succeeded"
        if not self.succeeded:
            self.route = ()

    def set_tracking(self, status):
        """Discard inputs from the previous localization epoch when tracking stops."""
        self.tracking = status == "tracking"
        if not self.tracking:
            self.pose = self.pose_ns = self.cloud_ns = None
            self.route = ()

    def gate(self, now_ns):
        """Return the reason for withholding a trajectory or None for a ready session."""
        if not self.tracking or self.pose is None or not fresh(self.pose_ns, now_ns, self.config.pose_max_age_s):
            return "waiting_for_localization"
        if not self.succeeded or not self.route:
            return "waiting_for_path"
        if math.dist(self.pose[:3], self.route[-1][:3]) <= self.config.goal_tolerance_m:
            return "reached"
        if not fresh(self.cloud_ns, now_ns, self.config.cloud_max_age_s):
            return "waiting_for_cloud"
        return None
