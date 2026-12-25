"""Measure recorded body paths against the annotated MVSim stairwell geometry."""

import math
import re

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from stairwell_planning import standing_data


# Sampling and projection tolerances are in meters, independent of the PCT map.
STEP = 0.01
MIN_PROGRESS = 1.0
END_GAP = 0.50
PROJECTION_JUMP = 0.92
BACKTRACK = 0.05
MAX_RISER = 0.25
HEIGHT_BAND = 0.30
END_XY = 0.30
END_Z = 0.25


class Polyline:
    """Parameterize native base poses by 3D arc length, retaining published attitudes."""

    def __init__(self, poses):
        """Remove consecutive stationary samples and validate XYZW quaternions."""
        values = np.asarray(poses, dtype=float)
        if (values.ndim != 2 or values.shape[1] != 7 or not np.isfinite(values).all()
                or not np.allclose(np.linalg.norm(values[:, 3:], axis=1), 1, atol=1e-4)):
            raise ValueError("Expected finite XYZ and normalized XYZW poses.")
        segments = np.linalg.norm(np.diff(values[:, :3], axis=0), axis=1)
        if not np.any(segments > 0):
            raise ValueError("A path requires at least one nonzero segment.")
        keep = np.r_[segments > 0, True]
        self.s = np.r_[0.0, np.cumsum(segments)][keep]
        self.xyz = values[keep, :3]
        self.rotation = Slerp(self.s, Rotation.from_quat(values[keep, 3:]))
        self.length = float(self.s[-1])

    def at(self, distances):
        """Return XYZ positions interpolated on the original polyline."""
        return np.column_stack([np.interp(distances, self.s, col) for col in self.xyz.T])

    def sample(self, start=0.0, stop=None, step=STEP):
        """Include both crop boundaries and keep all intervals at most step meters."""
        stop = self.length if stop is None else stop
        if not 0 <= start < stop <= self.length or not step > 0:
            raise ValueError("Invalid polyline interval or sampling step.")
        s = np.linspace(start, stop, math.ceil((stop - start) / step) + 1)
        return s, self.at(s), self.rotation(s).as_quat()


def shape_metrics(xyz, s):
    """Measure discrete 3D turning, horizontal heading and changes of grade per meter."""
    delta = np.diff(xyz, axis=0)
    run = np.linalg.norm(delta[:, :2], axis=1)
    pitch = np.arctan2(delta[:, 2], run)
    heading = np.unwrap(np.arctan2(delta[:, 1], delta[:, 0]))
    ds = np.diff(s)
    norms = np.linalg.norm(delta, axis=1)
    valid = (norms[1:] > 1e-9) & (norms[:-1] > 1e-9)
    bend = np.arctan2(np.linalg.norm(np.cross(delta[:-1], delta[1:]), axis=1),
                      (delta[:-1] * delta[1:]).sum(axis=1))
    curvature = bend[valid] / ((ds[1:] + ds[:-1])[valid] / 2)
    length = float(s[-1] - s[0])
    horizontal = (run[1:] > 1e-9) & (run[:-1] > 1e-9)
    return dict(length_m=length, mean_curvature=float(bend[valid].sum() / length) if valid.any() else None,
                peak_curvature=float(curvature.max()) if curvature.size else None,
                yaw_turn_per_m=float(np.abs(np.diff(heading)[horizontal]).sum() / length),
                pitch_change_per_m=float(np.abs(np.diff(pitch)[valid]).sum() / length),
                max_slope_deg=float(np.degrees(np.abs(pitch)).max()))


def project(reference, local, step=STEP):
    """Map local arc samples to closest segments in XYZ and detect nonlocal ties."""
    s, xyz, _ = local.sample(step=step)
    segments = np.diff(reference.xyz, axis=0)
    delta = xyz[:, None] - reference.xyz[:-1]
    t = np.clip((delta * segments).sum(axis=2) / (segments ** 2).sum(axis=1), 0, 1)
    gap = np.linalg.norm(delta - segments * t[:, :, None], axis=2)
    arc = reference.s[:-1] + np.diff(reference.s) * t
    indices = np.arange(len(s)), gap.argmin(axis=1)
    progress, deviation = arc[indices], gap[indices]
    tied = ((gap <= deviation[:, None] + 1e-6) &
            (np.abs(arc - progress[:, None]) > PROJECTION_JUMP)).any(axis=1)
    return dict(s=s, progress=progress, gap=deviation, ambiguous=tied)


def projection_stats(match):
    """Retain path quality warnings even if pairing is impossible."""
    p = match["progress"]
    return dict(advance_m=float(p[-1] - p[0]), deviation_m=float(match["gap"].max()),
                max_retreat_m=float((np.maximum.accumulate(p) - p).max()),
                max_jump_m=float(np.abs(np.diff(p)).max()), ambiguous=bool(match["ambiguous"].any()))


def match_interval(matches, minimum=MIN_PROGRESS, gap_limit=END_GAP):
    """Clip all curves to one forward PCT interval, or explain why pairing failed.

    Never sort nearest projections to manufacture forward progress on a switchback.
    Validate the entire native preview before interpolating either cut boundary.
    """
    issues = []
    for name, match in matches.items():
        stats = projection_stats(match)
        if stats["advance_m"] < -BACKTRACK:
            issues.append(name + ":backwards")
        elif stats["advance_m"] < minimum:
            issues.append(name + ":short")
        if stats["max_retreat_m"] > BACKTRACK:
            issues.append(name + ":retreat")
        if stats["ambiguous"] or stats["max_jump_m"] > PROJECTION_JUMP:
            issues.append(name + ":jump")
    left = max(float(m["progress"][0]) for m in matches.values())
    right = min(float(m["progress"][-1]) for m in matches.values())
    if right - left < minimum:
        issues.append("short_common")
    if issues:
        return {}, issues
    bounds = {"pct": (left, right)}
    for name, match in matches.items():
        p = np.maximum.accumulate(match["progress"])
        # Include stationary projection plateaus at the two original boundaries.
        lo = 0.0 if left == p[0] else float(np.interp(left, p, match["s"]))
        hi = float(match["s"][-1]) if right == match["progress"][-1] else float(np.interp(right, p, match["s"]))
        if lo >= hi or max(np.interp([lo, hi], match["s"], match["gap"])) > gap_limit:
            issues.append(name + ":offset")
        bounds[name] = (lo, hi)
    return ({} if issues else bounds), issues


def support_ranks():
    """Assign consecutive ranks to the two U-shaped stairs and their floor slabs."""
    # In the pinned scene each flight has 10 treads. The landing is rank 11
    # or 33 and the four coplanar pieces on each floor share one rank.
    result = {0: 0}
    for base, offset in ((412, 0), (510, 22)):
        result.update({base + i: offset + i + 1 for i in range(21)})
        result.update({base + i: offset + 22 for i in range(22, 26)})
    return result


def global_checks(key, request, path, scores):
    """Check both requested endpoints and the expected floor, flight or landing."""
    group, source, target, half = re.fullmatch(r"(floor|entrance|turn|up|down)([123])([123])([ab]?)", key).groups()
    a, b = 22 * (int(source) - 1), 22 * (int(target) - 1)
    sign = 1 if b > a else -1
    starts = {"floor": [a], "entrance": [a], "turn": [a + sign * 11]}
    start_range = range(1, 11) if half == "a" else range(12, 22)
    expected = starts.get(group, [a + sign * i for i in start_range])
    connected = scores["continuous"] and scores["start_rank"] in expected and scores["end_rank"] == b
    errors = path.xyz[[0, -1]] - np.array([request["start"][:3], request["goal"][:3]])
    xy, z = np.linalg.norm(errors[:, :2], axis=1), np.abs(errors[:, 2])
    endpoints = bool(np.all(xy <= END_XY) and np.all(z <= END_Z))
    return dict(start_xy_m=float(xy[0]), start_z_m=float(z[0]), goal_xy_m=float(xy[1]), goal_z_m=float(z[1]),
                endpoints=endpoints, connected=connected,
                global_pass=connected and endpoints and scores["supported"] and not scores["base_hit"])


class Stairwell:
    """Check center support and body clearance without simulating locomotion."""

    def __init__(self, model, origin):
        """Cache static world bounds and the D1 base collision box for repeated scoring."""
        self.model = model
        self.origin = origin
        self.data = standing_data(model)
        mujoco.mj_fwdPosition(model, self.data)
        self.height = float(model.key("standing").qpos[2])
        self.body = model.geom("BASE_LINK_collision").id
        self.ids = np.array([model.geom(f"stairwell_{i:04d}").id for i in range(609)])
        matrices = self.data.geom_xmat[self.ids].reshape(-1, 3, 3)
        boxes = model.geom_aabb[self.ids]
        self.center = self.data.geom_xpos[self.ids] + (matrices @ boxes[:, :3, None])[:, :, 0]
        self.half = (np.abs(matrices) @ boxes[:, 3:, None])[:, :, 0]
        self.top = self.center[:, 2] + self.half[:, 2]
        self.bottom = self.center[:, 2] - self.half[:, 2]
        ranks = support_ranks()
        self.walk = np.array(list(ranks))
        self.ranks = np.array(list(ranks.values()))
        self.terrain = np.isin(np.arange(len(self.ids)), self.walk)
        self.index = np.full(model.ngeom, -1, dtype=int)
        self.index[self.ids] = np.arange(len(self.ids))
        if (not np.allclose(np.abs(matrices[self.walk]), np.eye(3), atol=1e-6)
                or not np.all(model.geom_type[self.ids[self.walk]] == mujoco.mjtGeom.mjGEOM_BOX)):
            raise ValueError("Support annotations require axis-aligned boxes.")
        if not np.allclose(self.top[self.walk[[0, 11, 22, 36, -1]]], [0, 1.75, 3.5, 5.25, 7]):
            raise ValueError("The stairwell support annotations do not match this scene.")

    def support(self, world):
        """Find the highest walkable slab below or containing each center."""
        idx = self.walk
        within = np.all(np.abs(world[:, None, :2] - self.center[idx, :2]) <= self.half[idx, :2] + 1e-9, axis=2)
        # A center inside a tread must have negative height above that tread,
        # not several meters of apparent free space above the floor below.
        under = self.bottom[idx] <= world[:, 2, None]
        candidates = np.where(within & under, self.top[idx], -np.inf)
        # Equal-height seams belong to the later rank in ascending order.
        choice = len(idx) - 1 - np.argmax(candidates[:, ::-1], axis=1)
        z = candidates[np.arange(len(choice)), choice]
        found = np.isfinite(z)
        return np.where(found, self.ranks[choice], -1), np.where(found, z, np.nan)

    def clearance(self, pos, quat):
        """Return terrain and obstacle penetration and nearest obstacle separation in meters.

        Compute positive separation with MuJoCo geometry distances. A conservative
        AABB lower bound prunes distant shapes. A support surface overhead counts
        as an obstacle. Body contacts include the ground and treads unconditionally.
        """
        model, data = self.model, self.data
        data.qpos[:3] = pos
        data.qpos[3:7] = quat[[3, 0, 1, 2]]
        mujoco.mj_fwdPosition(model, data)
        contacts = data.contact
        body_hits = ((contacts.geom1 == self.body) & (model.geom_bodyid[contacts.geom2] == 0) |
                     (contacts.geom2 == self.body) & (model.geom_bodyid[contacts.geom1] == 0))
        hit = body_hits & (contacts.dist < -1e-5)
        other = np.where(contacts.geom1[hit] == self.body, contacts.geom2[hit], contacts.geom1[hit])
        ground = self.terrain & (self.bottom <= pos[2])
        terrain_hits = ground[self.index[other]]
        depths = -contacts.dist[hit]
        center = data.geom_xpos[self.body]
        half = np.abs(data.geom_xmat[self.body].reshape(3, 3)) @ model.geom_size[self.body]
        delta = np.maximum(0, np.abs(self.center - center) - self.half - half)
        lower = np.sum(delta ** 2, axis=1)
        lower[ground] = np.inf
        first = lower.argmin()
        clearance = mujoco.mj_geomDistance(model, data, self.body, self.ids[first], 100.0, None)
        if clearance > 0:
            for i in np.flatnonzero(lower < clearance ** 2):
                if i != first:
                    value = mujoco.mj_geomDistance(model, data, self.body, self.ids[i], clearance, None)
                    clearance = min(clearance, value)
        return (float(depths[terrain_hits].max(initial=0.0)), float(depths[~terrain_hits].max(initial=0.0)),
                max(0.0, clearance))

    def measure(self, path, start=0.0, stop=None, step=STEP):
        """Score a full path or a clipped portion, keeping the per-sample evidence."""
        s, xyz, quat = path.sample(start, stop, step)
        world = xyz + self.origin
        rank, ground = self.support(world)
        valid = rank >= 0
        height_error = world[:, 2] - ground - self.height
        jumps = (np.abs(np.diff(rank)) > 1) | (np.abs(np.diff(ground)) > MAX_RISER + 1e-8)
        terrain, obstacle, clearance = np.array([self.clearance(p, q) for p, q in zip(world, quat, strict=True)]).T
        penetration = np.maximum(terrain, obstacle)
        continuous = bool(valid.all() and not jumps.any())
        height_ok = bool(valid.all() and np.max(np.abs(height_error)) <= HEIGHT_BAND)
        scores = dict(**shape_metrics(xyz, s), samples=len(s), start_rank=int(rank[0]), end_rank=int(rank[-1]),
                      missing_support=int((~valid).sum()), jumps=int(jumps.sum()),
                      continuous=continuous, height_ok=height_ok, supported=continuous and height_ok,
                      height_mae_m=float(np.mean(np.abs(height_error[valid]))) if valid.any() else None,
                      height_max_m=float(np.max(np.abs(height_error[valid]))) if valid.any() else None,
                      base_hit=bool(penetration.any()), start_hit=bool(penetration[0]),
                      penetration_m=float(penetration.max()),
                      terrain_hit=bool(terrain.any()), obstacle_hit=bool(obstacle.any()),
                      first_hit_m=float(s[penetration > 0][0] - s[0]) if penetration.any() else None,
                      min_clearance_m=float(clearance.min()), mean_clearance_m=float(clearance.mean()))
        trace = np.column_stack((s - s[0], xyz, rank, ground - self.origin[2], height_error, penetration,
                                 clearance, terrain, obstacle, quat))
        return scores, trace
