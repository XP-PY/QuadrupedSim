"""Serve the licensed AnyGrasp detector on loopback with native jaw-center poses."""

import argparse
import base64
from http.server import BaseHTTPRequestHandler, HTTPServer
import io
import json
import os
from pathlib import Path
import sys

import numpy as np


def load_detector(directory, checkpoint, width, height):
    """Initialize the SDK in its detection directory so it can find its license."""
    sys.path.insert(0, str(directory))
    os.chdir(directory)
    from gsnet import create_detector

    detector = create_detector(argparse.Namespace(
        checkpoint_path=str(checkpoint), max_gripper_width=width, gripper_height=height,
    ))
    if detector is None:
        raise RuntimeError("AnyGrasp initialization failed. Check the license for this machine.")
    return detector


def predict(detector, request):
    """Predict native SDK grasps on a nonempty region of an optical-frame cloud."""
    def array(key):
        """Reject serialized Python objects in requests."""
        data = base64.b64decode(request[key + "_base64"], validate=True)
        return np.load(io.BytesIO(data), allow_pickle=False)

    points = np.ascontiguousarray(array("points"), dtype=np.float32)
    mask = array("region")
    limit = int(request["top_k"])
    if (points.ndim != 2 or points.shape[1] != 3 or not 100 <= len(points) <= 100000
            or not np.isfinite(points).all() or not 1 <= limit <= 200):
        raise ValueError("Expected 100 to 100000 finite XYZ points and a top_k from 1 to 200.")
    # An empty steering mask would silently switch the SDK to unrestricted detection.
    if mask.dtype != np.bool_ or mask.shape != (len(points),) or mask.sum() < 50:
        raise ValueError("Expected one boolean per scene point and at least 50 target points.")
    group = detector.get_grasp(points, {
        "dense_grasp": False, "collision_detection": True,
        "region_steering": mask, "approach_steering": None, "approach_thresh": float(np.pi),
    })
    if group is None or not len(group):
        poses, scores, widths, depths = np.empty((0, 4, 4)), np.empty(0), np.empty(0), np.empty(0)
    else:
        group = group.nms().sort_by_score()[:limit]
        poses = np.repeat(np.eye(4)[None], len(group), axis=0)
        poses[:, :3, :3] = group.rotation_matrices
        poses[:, :3, 3] = group.translations
        scores, widths, depths = group.scores, group.widths, group.depths
    reply = {}
    for key, values in (("poses", poses), ("scores", scores), ("widths", widths), ("depths", depths)):
        stream = io.BytesIO()
        np.save(stream, values, allow_pickle=False)
        reply[key + "_base64"] = base64.b64encode(stream.getvalue()).decode("ascii")
    return reply


class Handler(BaseHTTPRequestHandler):
    """Serialize requests to one GPU detector and expose its frame convention."""

    def _reply(self, status, body):
        """Return a JSON success or error response."""
        payload = json.dumps(body).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        """Advertise readiness only after detector initialization succeeds."""
        if self.path != "/health":
            return self._reply(404, {"error": "Unknown endpoint."})
        self._reply(200, {"ready": True, "coordinates": "native_sdk_jaw_center",
                          "maximum_width_m": self.server.width})

    def do_POST(self):
        """Bound incoming cloud sizes and keep serving after invalid requests."""
        if self.path != "/plan":
            return self._reply(404, {"error": "Unknown endpoint."})
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 12000000:
                raise ValueError("Invalid AnyGrasp request size.")
            result = predict(self.server.detector, json.loads(self.rfile.read(length)))
        except (ValueError, KeyError, TypeError, EOFError) as error:
            return self._reply(400, {"error": str(error)})
        except Exception as error:
            return self._reply(500, {"error": str(error)})
        self._reply(200, result)


def main():
    """Serve an SDK installation independent of the ROS Python environment."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sdk", type=Path, required=True, help="Root of the AnyGrasp SDK checkout.")
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--port", type=int, default=8117)
    parser.add_argument("--width", type=float, default=0.074, help="Maximum jaw gap in meters.")
    parser.add_argument("--height", type=float, default=0.025, help="Finger span in meters.")
    args = parser.parse_args()
    directory = args.sdk.resolve() / "grasp_detection"
    if not (directory / "license/licenseCfg.json").is_file():
        parser.error(f"Missing machine-specific AnyGrasp license in {directory / 'license'}.")
    if not args.checkpoint.is_file():
        parser.error(f"Missing AnyGrasp checkpoint: {args.checkpoint}.")
    if not 0 < args.width <= 0.1 or not 0 < args.height or not 1 <= args.port <= 65535:
        parser.error("Check the detector port and the gripper dimensions in meters.")
    detector = load_detector(directory, args.checkpoint.resolve(), args.width, args.height)
    with HTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.detector = detector
        server.width = args.width
        print(f"AnyGrasp is listening on 127.0.0.1:{args.port}.", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
