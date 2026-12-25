"""Map and request contracts shared by 3D global planning adapters."""

from dataclasses import dataclass
import math
from numbers import Real
from pathlib import Path
from typing import Iterable


# One base pose in the map frame, in ROS XYZ (m) and quaternion XYZW order.
Pose = tuple[float, float, float, float, float, float, float]


def checked_pose(values) -> Pose:
    """Validate a full 3D pose without projecting it onto a floor."""
    try:
        components = tuple(values)
        if any(not isinstance(value, Real) or isinstance(value, bool) for value in components):
            raise ValueError("Expected numeric pose components.")
        pose = tuple(float(value) for value in components)
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError("Expected XYZ and XYZW pose components.") from error
    if (len(pose) != 7 or not all(map(math.isfinite, pose))
            or not math.isclose(math.hypot(*pose[3:]), 1.0, abs_tol=1e-4)):
        raise ValueError("Expected finite XYZ in meters and a unit XYZW quaternion.")
    return pose


@dataclass(frozen=True)
class PlanningConfig:
    """Inputs shared by the planner launcher and runtime adapter.

    Attributes:
        map_path: Absolute path to the selected backend's planning map.
        map_frame: Common coordinate frame for both endpoints and every waypoint.
        base_frame: Robot reference frame used by the localization pose.
        use_sim_time: Whether to consume an existing ROS simulation clock.
        start: Fixed base pose or None to sample a live localization pose.
        goal: Fixed base pose or None to wait for a goal topic.
        max_age_s: Maximum live localization pose age in seconds.
    """

    map_path: Path
    map_frame: str
    base_frame: str
    use_sim_time: bool
    start: Pose | None
    goal: Pose | None
    max_age_s: float


def _endpoint(settings, dynamic_mode):
    """Parse a manual base pose or a single live input source."""
    if not isinstance(settings, dict) or settings.get("mode") not in ("manual", dynamic_mode):
        raise ValueError(f"Set the pose mode to manual or {dynamic_mode}.")
    if settings["mode"] == dynamic_mode:
        if "position" in settings or "orientation" in settings:
            raise ValueError(f"A {dynamic_mode} pose cannot also specify a manual pose.")
        return None
    xyz, quat = settings.get("position"), settings.get("orientation")
    if not isinstance(xyz, list) or len(xyz) != 3 or not isinstance(quat, list) or len(quat) != 4:
        raise ValueError("A manual pose requires position [x, y, z] and orientation [x, y, z, w].")
    return checked_pose(xyz + quat)


def planning_config(profile, experiment, override="") -> PlanningConfig:
    """Resolve the planning map and pose inputs without opening a sensor pipeline.

    Relative map paths in YAML are relative to the experiment file. A launch
    override uses the caller's working directory. Map decoding and conversion
    from native planner coordinates belong to the selected adapter.
    """
    if profile.get("task") != "global_planning":
        raise ValueError("Set task to global_planning.")
    settings = profile.get("map")
    if not isinstance(settings, dict):
        raise ValueError("Global planning requires a map section.")
    name = override or settings.get("path")
    if not isinstance(name, str) or not name.strip():
        raise ValueError("Set map.path or pass map_path:=<planning map>.")
    path = Path(name).expanduser()
    if not override:
        path = Path(experiment).parent / path
    path = path.resolve()
    if not path.is_file() or not path.stat().st_size:
        raise ValueError(f"Expected a nonempty planning map file at {path}.")
    if "origin" in settings:
        raise ValueError("Omit map.origin and align the planning map with the localization frame.")
    frame, base = settings.get("frame", "map"), profile.get("base_frame", "base_link")
    if (any(not isinstance(f, str) or not f or f.startswith("/") or any(c.isspace() for c in f)
            for f in (frame, base)) or frame == base):
        raise ValueError("Set distinct map and base frame names without whitespace or leading slashes.")
    clock = profile.get("use_sim_time", False)
    if not isinstance(clock, bool):
        raise ValueError("Set use_sim_time to a boolean.")
    start = _endpoint(profile.get("start"), "localization")
    goal = _endpoint(profile.get("goal"), "topic")
    age = profile["start"].get("max_age_s", 1.0)
    if type(age) not in (int, float) or not math.isfinite(age) or age <= 0:
        raise ValueError("Set start.max_age_s to a finite positive duration in seconds.")
    return PlanningConfig(path, frame, base, clock, start, goal, float(age))


@dataclass(frozen=True, eq=False)
class PlanRequest:
    """One immutable query whose identity also distinguishes repeated goals.

    Attributes:
        start: Snapshot of the starting base pose in the map frame.
        goal: Requested destination base pose in the same frame.
    """

    start: Pose
    goal: Pose


class PlanningSession:
    """Coordinate one planner without depending on its search or map representation.

    Call from serialized callbacks. Poll on a timer, dispatch each returned
    request once, and return that exact object with the backend's result.
    """

    def __init__(self, config: PlanningConfig):
        """Initialize an empty path and wait for the configured inputs."""
        self.config = config
        self.goal = config.goal
        self._tracking = False
        self._pose = config.start
        self._stamp = None
        self._pending = None
        self.path: tuple[Pose, ...] = ()
        self._reset()

    def _reset(self):
        """Invalidate the previous request and result before accepting a replacement."""
        self.path = ()
        self._pending = None
        if self.goal is None:
            self.status = "waiting_for_goal"
        elif self._pose is None:
            self.status = "waiting_for_localization"
        else:
            self.status = "ready"

    def set_goal(self, frame: str, pose):
        """Replace a topic goal and withdraw the old path, even on invalid input."""
        if self.config.goal is not None:
            raise ValueError("The goal is fixed by the experiment.")
        self.goal = None
        try:
            if frame != self.config.map_frame:
                raise ValueError("Goal frame does not match the planning map.")
            self.goal = checked_pose(pose)
        finally:
            self._reset()

    def set_tracking(self, status: str):
        """Require a new live pose after any interruption of tracking."""
        self._tracking = status == "tracking"
        if not self._tracking and self.config.start is None:
            self._drop_pose()

    def _drop_pose(self):
        """Withdraw all results derived from an expired or invalid pose."""
        self._pose = self._stamp = None
        self._reset()

    def set_pose(self, frame: str, pose, stamp: float):
        """Accept a timestamped base pose only while localization is tracking."""
        if self.config.start is not None:
            raise ValueError("The start is fixed by the experiment.")
        if not self._tracking:
            return
        try:
            if frame != self.config.map_frame or not math.isfinite(stamp):
                raise ValueError("Invalid localization frame or timestamp.")
            self._check_time(stamp)
            self._pose = checked_pose(pose)
            self._stamp = stamp
            if self.status == "waiting_for_localization":
                self.status = "ready"
        except ValueError:
            self._drop_pose()
            raise

    def _check_time(self, now: float):
        """Reject stale and future poses, including after simulation time jumps."""
        if self._stamp is not None and not 0 <= now - self._stamp <= self.config.max_age_s:
            self._drop_pose()

    def poll(self, now: float) -> PlanRequest | None:
        """Expire stale localization and issue a single request for a ready goal."""
        self._check_time(now)
        if self.status != "ready":
            return None
        self.status = "planning"
        self._pending = PlanRequest(self._pose, self.goal)
        return self._pending

    def fail(self, request: PlanRequest) -> bool:
        """Record a backend error unless the request has already been retired."""
        if request is not self._pending or self._pending is None:
            return False
        self._pending = None
        self.status = "failed"
        return True

    def finish(self, request: PlanRequest, path: Iterable[Pose] | None, now: float) -> bool:
        """Accept a map-frame result only if the same request is still current.

        None denotes an unreachable goal. An empty or malformed path is an
        adapter error. Late replies after preemption or loss of tracking are
        discarded without replacing a newer result.
        """
        self._check_time(now)
        if request is not self._pending or self._pending is None:
            return False
        self._pending = None
        if path is None:
            self.status = "no_path"
            return True
        self.status = "failed"
        poses = tuple(checked_pose(pose) for pose in path)
        if not poses:
            raise ValueError("A successful plan must contain at least one 3D pose.")
        self.path = poses
        self.status = "succeeded"
        return True
