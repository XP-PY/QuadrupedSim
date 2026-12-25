"""Common map, initialization, and frame conventions for localization adapters."""

from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


def rigid_pose(position, orientation):
    """Build a rigid transform from meters and a ROS-order XYZW unit quaternion."""
    xyz = np.asarray(position, dtype=float)
    q = np.asarray(orientation, dtype=float)
    if (xyz.shape != (3,) or not np.isfinite(xyz).all() or q.shape != (4,)
            or not np.isclose(np.linalg.norm(q), 1.0, atol=1e-4)):
        raise ValueError("Expected a finite XYZ position and a unit XYZW quaternion.")
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(q).as_matrix()
    matrix[:3, 3] = xyz
    return matrix


def initial_pose(settings):
    """Resolve a map-to-base seed or wait for a geometry_msgs initial pose."""
    if not isinstance(settings, dict):
        raise ValueError("Set initial_pose.mode to manual or topic.")
    if settings.get("mode") == "topic":
        return None
    if settings.get("mode") != "manual":
        raise ValueError("Set initial_pose.mode to manual or topic.")
    return rigid_pose(settings.get("position"), settings.get("orientation"))


def prior_map(profile, experiment, override=""):
    """Resolve the PCD relative to its experiment or a command-line override.

    Returns:
        The absolute PCD path and the navigation frame name. The adapter
        handles the conversion from the stored coordinate system.
    """
    settings = profile.get("map")
    if not isinstance(settings, dict):
        raise ValueError("Localization requires map.path and map.frame.")
    if not isinstance(settings.get("publish", False), bool) or not isinstance(profile.get("publish_tf", True), bool):
        raise ValueError("Set map.publish and publish_tf to boolean values.")
    frame = settings.get("frame", "map")
    frames = [frame, profile.get("odom_frame", "odom"), profile.get("base_frame", "base_link")]
    if any(not isinstance(f, str) or not f or f.startswith("/") or any(c.isspace() for c in f)
           for f in frames) or len(set(frames)) != 3:
        raise ValueError("Set three distinct, nonempty map, odom and base frame names without leading slashes.")
    value = override or settings.get("path")
    if not isinstance(value, str) or not value.strip():
        raise ValueError("Set map.path or pass map_path:=<localization.pcd>.")
    path = Path(value).expanduser()
    if not override:
        path = Path(experiment).parent / path
    path = path.resolve()
    if path.suffix.lower() != ".pcd" or path.name.endswith(".pct-source.pcd") or not path.is_file():
        raise ValueError(f"Expected an existing localization PCD at {path}.")
    with path.open("rb") as stream:
        header = stream.read(4096).split(b"DATA ", 1)
    rows = [line.split() for line in header[0].splitlines()]
    fields = {row[0]: row[1:] for row in rows if len(row) > 1}
    if (len(header) != 2 or not {b"x", b"y", b"z"}.issubset(fields.get(b"FIELDS", []))
            or int(fields.get(b"POINTS", [0])[0]) < 1):
        raise ValueError(f"Expected a nonempty XYZ PCD at {path}.")
    return path, frame


def map_from_pcd(settings, path, imu_from_base):
    """Align a native FAST-LIO map using the first recorded IMU pose if requested.

    For an already prepared map the cloud coordinates are preserved. The
    first_base convention requires the original session's adjacent odometry.tum
    and the same sensor extrinsics that were used during mapping.
    """
    origin = settings.get("origin", "pcd")
    if origin == "pcd":
        return np.eye(4)
    if origin != "first_base":
        raise ValueError("Set map.origin to pcd or first_base.")
    trajectory = path.with_name("odometry.tum")
    if not trajectory.is_file():
        raise ValueError(f"first_base requires the original IMU trajectory at {trajectory}.")
    with trajectory.open(encoding="utf-8") as stream:
        line = next((s for s in stream if s.strip() and not s.lstrip().startswith("#")), "")
    row = np.asarray(line.split(), dtype=float)
    if row.shape != (8,) or not np.isfinite(row).all():
        raise ValueError(f"Invalid first TUM pose in {trajectory}.")
    return np.linalg.inv(rigid_pose(row[1:4], row[4:]) @ imu_from_base)


def base_twist(previous, current, dt):
    """Estimate linear and angular velocities in the current base from local odometry."""
    if dt <= 0:
        raise ValueError("Odometry timestamps must increase.")
    relative = np.linalg.inv(current) @ previous
    return -relative[:3, 3] / dt, -Rotation.from_matrix(relative[:3, :3]).as_rotvec() / dt


def read_profile(path):
    """Read a localization experiment from the same file used by the launcher."""
    with Path(path).open(encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    if not isinstance(document, dict):
        raise ValueError(f"Expected a YAML mapping in {path}.")
    return document


class TrackingState:
    """Gate map outputs on fresh odometry and successful corrections after seeding."""

    def __init__(self, odom_timeout_s, correction_timeout_s):
        """Start without a seed or a valid global alignment, using ROS seconds."""
        self.odom_timeout = odom_timeout_s
        self.correction_timeout = correction_timeout_s
        self.odom = None
        self.reset()

    def reset(self):
        """Forget the global alignment while preserving continuous local odometry."""
        self.seed = None
        self.correction = None

    def fresh_odom(self, now):
        """Return whether the latest odometry arrived within its timeout."""
        return self.odom is not None and 0 <= now - self.odom <= self.odom_timeout

    def update_odom(self, now):
        """Require a new correction after an interruption of the input stream."""
        if not self.fresh_odom(now):
            self.correction = None
        self.odom = now

    def accept(self, stamp, now):
        """Record a fresh, ordered correction from the current initialization only."""
        if (self.seed is None or stamp < self.seed or not self.fresh_odom(now)
                or now - stamp > self.correction_timeout
                or (self.correction is not None and stamp <= self.correction)):
            return False
        self.correction = stamp
        return True

    def status(self, now):
        """Report whether global poses and corrected clouds are safe to publish."""
        if self.seed is None:
            return "waiting_initial_pose"
        if not self.fresh_odom(now):
            return "lost"
        if self.correction is None:
            return "initializing" if now - self.seed <= self.correction_timeout else "lost"
        return "tracking" if now - self.correction <= self.correction_timeout else "lost"
