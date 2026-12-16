"""Adapt AnyGrasp's camera-frame jaw centers to the project's two-finger TCP."""

import base64
from http.client import HTTPConnection, HTTPException
import io
import json

import numpy as np

from visual_grasping.interfaces import GraspCandidate, Observation, TargetSelected
from visual_grasping.tool_geometry import pad_center


def _encode(array):
    """Send a typed NumPy array without pickle over the detector's JSON interface."""
    stream = io.BytesIO()
    np.save(stream, array, allow_pickle=False)
    return base64.b64encode(stream.getvalue()).decode("ascii")


def _decode(payload):
    """Read a numeric NPY array returned by the detector."""
    stream = io.BytesIO(base64.b64decode(payload, validate=True))
    return np.asarray(np.load(stream, allow_pickle=False), dtype=float)


def _request(port, path, timeout, body=None):
    """Talk only to the loopback HTTP service, including through a local tunnel."""
    connection = HTTPConnection("127.0.0.1", port, timeout=timeout)
    try:
        if body is None:
            connection.request("GET", path)
        else:
            connection.request("POST", path, json.dumps(body), {"Content-Type": "application/json"})
        response = connection.getresponse()
        data = json.load(response)
        if not isinstance(data, dict):
            raise ValueError("Expected a JSON object.")
        if response.status != 200 or data.get("error"):
            raise RuntimeError(f"AnyGrasp rejected the request: {data.get('error', response.status)}")
        return data
    except (OSError, HTTPException, ValueError) as error:
        raise RuntimeError(f"AnyGrasp request to 127.0.0.1:{port}{path} failed: {error}") from error
    finally:
        connection.close()


def healthy(port, timeout_ms):
    """Require native jaw-center coordinates to avoid applying a TCP offset twice."""
    try:
        reply = _request(port, "/health", timeout_ms / 1000)
    except RuntimeError:
        return False
    return reply.get("ready") is True and reply.get("coordinates") == "native_sdk_jaw_center"


def _sample(points, mask, limit):
    """Preserve small target regions while sampling the surrounding scene for collisions."""
    if len(points) > limit:
        foreground = np.flatnonzero(mask)
        background = np.flatnonzero(~mask)
        count = max(limit - len(background), min(len(foreground), limit // 2))
        indices = np.sort(np.concatenate([
            foreground[np.linspace(0, len(foreground) - 1, count, dtype=int)],
            background[np.linspace(0, len(background) - 1, limit - count, dtype=int)],
        ]))
        points, mask = points[indices], mask[indices]
    return np.ascontiguousarray(points, dtype=np.float32), mask


class AnyGrasp:
    """Generate region-steered grasps using a separately licensed detection service."""

    def __init__(self, config, tool):
        """Read the endpoint, sampling budget and simulated jaw limits in meters."""
        self.port = int(config.get("anygrasp_port", 8117))
        self.limit = int(config.get("anygrasp_max_candidates", 36))
        self.max_points = int(config.get("anygrasp_max_points", 100000))
        self.minimum = tool["min_gap_m"]
        self.maximum = tool["max_gap_m"]
        self.tool = tool
        if not 1 <= self.port <= 65535 or not 1 <= self.limit <= 200:
            raise ValueError("AnyGrasp requires a valid port and 1 to 200 candidates.")
        if not 100 <= self.max_points <= 100000:
            raise ValueError("AnyGrasp max_points must be between 100 and 100000.")

    def generate(self, target: TargetSelected, observation: Observation) -> list[GraspCandidate]:
        """Send a scene and aligned region mask, then convert native poses to planning TCPs.

        The SDK uses +X for approach and +Y for opening. The project uses
        +Z for approach and +X for opening. Match the predicted fingertip
        position to the simulated finger geometry when insertion depth is available.
        """
        points, mask = _sample(observation.camera_points_m, target.mask_for_points(observation),
                               self.max_points)
        if len(points) < 100 or mask.sum() < 50:
            raise ValueError("AnyGrasp requires at least 100 scene points and 50 target points.")
        if not healthy(self.port, 3000):
            raise RuntimeError(f"AnyGrasp is unavailable on port {self.port}. Start serve_anygrasp.sh "
                               "or forward a compatible detector service.")
        reply = _request(self.port, "/plan", 60, {
            "points_base64": _encode(points), "region_base64": _encode(mask), "top_k": self.limit,
        })
        try:
            poses = _decode(reply["poses_base64"])
            scores = _decode(reply["scores_base64"])
            widths = _decode(reply["widths_base64"])
            # Older jaw-center services do not expose the SDK's insertion depth.
            depths = _decode(reply["depths_base64"]) if "depths_base64" in reply else None
        except (KeyError, TypeError, ValueError, EOFError) as error:
            raise RuntimeError("Invalid AnyGrasp response arrays.") from error
        if (scores.ndim != 1 or poses.shape != (scores.size, 4, 4)
                or widths.shape != scores.shape or (depths is not None and depths.shape != scores.shape)):
            raise RuntimeError("Inconsistent AnyGrasp pose, score or width dimensions.")

        candidates = []
        for index in np.argsort(-scores):
            native = poses[index]
            rotation = native[:3, :3]
            width = float(widths[index])
            if (not self.minimum <= width <= self.maximum or not np.isfinite(scores[index])
                    or (depths is not None and (not np.isfinite(depths[index]) or depths[index] < 0))
                    or not np.all(np.isfinite(native)) or not np.allclose(native[3], [0, 0, 0, 1])
                    or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-4)
                    or np.linalg.det(rotation) <= 0):
                continue
            pose = observation.planning_from_camera @ native[:, [1, 2, 0, 3]]
            if depths is not None:
                tip = pad_center(self.tool, width)[2] + self.tool["finger_depth_m"] / 2
                tip_from_tcp = tip - self.tool["mount_tcp_m"][2]
                pose[:3, 3] += (depths[index] - tip_from_tcp) * pose[:3, 2]
            candidates.append(GraspCandidate(
                pose, observation.planning_frame, observation.stamp_ns, float(scores[index]),
                opening_m=width, source="anygrasp",
            ))
            if len(candidates) == self.limit:
                break
        return candidates
