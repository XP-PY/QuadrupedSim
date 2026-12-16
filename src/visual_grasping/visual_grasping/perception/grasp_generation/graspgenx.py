"""Generate scored TCP poses through the GraspGen-X inference service."""

import msgpack
import msgpack_numpy
import numpy as np
import zmq

from visual_grasping.interfaces import GraspCandidate, Observation, TargetSelected
from visual_grasping.tool_geometry import pad_center


class GraspGenX:
    """Client for the upstream GraspGen-X serving protocol."""

    def __init__(self, config, tool):
        """Derive the palm-frame sweep boxes from the simulated inner finger volume."""
        self.address = f"tcp://127.0.0.1:{int(config['graspgenx_port'])}"
        self.samples = int(config["graspgenx_samples"])
        self.limit = int(config["max_candidates"])
        # The linkage sits beyond a long motor housing. Express the network's
        # sweep and TCP in a common frame at the front of that housing.
        origin = np.zeros(3)
        if tool.get("link_radius_m"):
            origin[2] = tool["palm_center_m"][2] + tool["palm_size_m"][2] / 2
        self.tcp = tool["mount_tcp_m"] - origin
        self.overhead = float(config.get("overhead_preference_weight", 0)) if tool.get("link_radius_m") else 0.0
        center = pad_center(tool, tool["max_gap_m"]) - origin
        midpoint = (tool["max_gap_m"] + tool["min_gap_m"]) / 2
        self.sweep = {
            "extents_open": [tool["max_gap_m"], tool["finger_span_m"], tool["finger_depth_m"]],
            "extents_mid": [midpoint, tool["finger_span_m"], tool["finger_depth_m"]],
            "offset_open": center.tolist(),
            "offset_mid": (pad_center(tool, midpoint) - origin).tolist(),
            "fingertip_depth": float(center[2] + tool["finger_depth_m"] / 2),
        }

    def generate(self, target: TargetSelected, observation: Observation) -> list[GraspCandidate]:
        """Return scored TCP poses from the pretrained generator."""
        points = observation.scene_points_m[target.mask_for_points(observation)]
        return self.generate_points(points, observation.planning_frame, observation.stamp_ns)

    def generate_points(self, points, frame, stamp_ns):
        """Predict TCPs in the input cloud frame for a metric scan or CAD surface."""
        points = np.ascontiguousarray(points, dtype=np.float32)
        if points.ndim != 2 or points.shape[1] != 3 or not len(points) or not np.isfinite(points).all():
            raise ValueError("Expected a nonempty N x 3 point cloud with finite coordinates.")
        if len(points) > 12000:
            indices = np.linspace(0, len(points) - 1, 12000, dtype=int)
            points = points[indices]
        request = {
            "action": "infer_object", "point_cloud": points,
            "sweep_volume_params": self.sweep, "num_grasps": self.samples,
            "planner": "diffusion",
        }
        with zmq.Context.instance().socket(zmq.REQ) as connection:
            connection.setsockopt(zmq.LINGER, 0)
            connection.setsockopt(zmq.RCVTIMEO, 45000)
            connection.setsockopt(zmq.SNDTIMEO, 3000)
            connection.connect(self.address)
            try:
                connection.send(msgpack.packb(request, default=msgpack_numpy.encode, use_bin_type=True))
                reply = msgpack.unpackb(connection.recv(), raw=False, object_hook=msgpack_numpy.decode)
            except zmq.ZMQError as error:
                raise RuntimeError(f"GraspGen-X did not respond at {self.address}: {error}.") from error
        if reply.get("error"):
            raise RuntimeError(f"GraspGen-X inference failed: {reply['error']}.")
        poses = np.asarray(reply["grasps"], dtype=float)
        scores = np.asarray(reply["confidences"], dtype=float)
        candidates = []
        # Apply the planner's preference before truncation so side grasps
        # cannot displace all reachable approaches for a wide gripper.
        rank = scores + self.overhead * np.maximum(0.0, -poses[:, 2, 2]) if len(poses) else scores
        for index in np.argsort(-rank):
            pose = poses[index].copy()
            if pose.shape != (4, 4) or not np.isfinite(pose).all() or not np.isfinite(scores[index]):
                continue
            # The upstream sweep boxes are defined relative to the palm, not the TCP.
            pose[:3, 3] += pose[:3, :3] @ self.tcp
            candidates.append(GraspCandidate(
                pose, frame, stamp_ns, float(scores[index]),
                source="graspgenx",
            ))
            if len(candidates) == self.limit:
                break
        return candidates
