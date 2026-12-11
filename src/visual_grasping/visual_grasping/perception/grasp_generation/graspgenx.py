"""Generate scored TCP poses through the GraspGen-X inference service."""

import msgpack
import msgpack_numpy
import numpy as np
import zmq

from visual_grasping.interfaces import GraspCandidate, Observation, TargetSelected


class GraspGenX:
    """Client for the upstream GraspGen-X serving protocol."""

    def __init__(self, config, tool):
        """Derive the palm-frame sweep boxes from the simulated inner finger volume."""
        self.address = f"tcp://127.0.0.1:{int(config['graspgenx_port'])}"
        self.samples = int(config["graspgenx_samples"])
        self.limit = int(config["max_candidates"])
        self.tcp = tool["mount_tcp_m"]
        center = tool["finger_sweep_center_m"]
        midpoint = (tool["max_gap_m"] + tool["min_gap_m"]) / 2
        self.sweep = {
            "extents_open": [tool["max_gap_m"], tool["finger_span_m"], tool["finger_depth_m"]],
            "extents_mid": [midpoint, tool["finger_span_m"], tool["finger_depth_m"]],
            "offset_open": center.tolist(),
            "offset_mid": center.tolist(),
            "fingertip_depth": float(center[2] + tool["finger_depth_m"] / 2),
        }

    def generate(self, target: TargetSelected, observation: Observation) -> list[GraspCandidate]:
        """Return scored TCP poses from the pretrained generator."""
        points = observation.scene_points_m[target.mask_for_points(observation)]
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
        for index in np.argsort(-scores):
            pose = poses[index].copy()
            if pose.shape != (4, 4) or not np.isfinite(pose).all() or not np.isfinite(scores[index]):
                continue
            # The upstream sweep boxes are defined relative to the palm, not the TCP.
            pose[:3, 3] += pose[:3, :3] @ self.tcp
            candidates.append(GraspCandidate(
                pose, observation.planning_frame, observation.stamp_ns, float(scores[index]),
                source="graspgenx",
            ))
            if len(candidates) == self.limit:
                break
        return candidates
