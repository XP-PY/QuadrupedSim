"""Run an official GPU backend in its own Python process, including from ROS 2."""

from dataclasses import asdict
from multiprocessing.connection import Connection
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import traceback

import numpy as np

from visual_grasping.configuration import CAD_TRACKERS
from visual_grasping.interfaces import Observation, TargetSelected
from visual_grasping.perception.target_tracking import TargetPose, TrackingStatus, seed_mask


class TrackerProcess:
    """Provide the same tracker interface across isolated Python and NumPy versions."""

    def __init__(self, config, name, scene, backend=None):
        """Prepare one object stream. Enter the context before sending observations.

        Args:
            config: Settings from wrist_tracking.yaml.
            name: Key into the known mesh catalog, ignored for model-free tracking.
            scene: MJCF scene to use for stock CAD geometry.
            backend: Optional override for the configured tracker.
        """
        self.backend = backend or config["tracker"]
        if self.backend not in (*CAD_TRACKERS, "point2pose"):
            raise ValueError(f"Unsupported pose tracker: {self.backend}")
        options = config[self.backend].copy()
        if self.backend == "m3t":
            options = {**config["foundationpose"], **options}
        if self.backend in CAD_TRACKERS:
            options.pop("meshes", None)
            options["mesh"] = config["foundationpose"]["meshes"][name]
            options["scene"] = str(scene)
        self.options = options
        self.last_status = None
        self.process = None

    def __enter__(self):
        """Launch a private worker with an inherited socket, never a network listener."""
        workspace = Path(os.environ.get("SHARED_ROOT", Path.cwd().parent))
        root = Path(os.environ.get("TRACKING_RUNTIME_DIR", workspace / ".cache/quadrupedsim/tracking"))
        runtime = "foundationpose" if self.backend in ("foundationpose", "m3t") else "point2pose"
        python = root / runtime / "bin/python"
        if not python.is_file():
            raise FileNotFoundError(f"Run setup_tracking.sh {runtime} first.")
        env = os.environ.copy()
        source = Path(__file__).resolve().parents[3]
        packages = (["FoundationPose", "segment-anything-2-real-time"] if runtime == "foundationpose" else
                    ["point-to-pose", "tapnet", "LightGlue", "segment-anything-2-real-time"])
        if self.backend == "m3t":
            packages.append("m3t-build")
        # Do not import the ROS overlay's binary packages in the GPU environment.
        env["PYTHONPATH"] = os.pathsep.join([str(source), *(str(root / p) for p in packages)])
        env.update(SHARED_ROOT=str(workspace), TRACKING_RUNTIME_DIR=str(root),
                   OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="2", MPLBACKEND="Agg")
        if env.get("TRACKING_DRIVER_LIBS"):
            env["LD_LIBRARY_PATH"] = env["TRACKING_DRIVER_LIBS"] + ":" + env.get("LD_LIBRARY_PATH", "")
        parent, child = socket.socketpair()
        with child, parent:
            self.process = subprocess.Popen(
                [str(python), "-m", __name__, str(child.fileno()), self.backend],
                env=env, pass_fds=(child.fileno(),),
            )
            self.connection = Connection(parent.detach())
        try:
            self._request(self.options)
        except BaseException:
            self.close()
            raise
        return self

    def _request(self, message, timeout=180.0):
        """Send only built-in values over the private channel and surface backend errors."""
        if self.process is None:
            raise RuntimeError("Open the tracker with a context manager first.")
        self.connection.send(message)
        if not self.connection.poll(timeout):
            # Allow the caller to stop a monitored arm action before waiting for GPU cleanup.
            self.finish()
            raise TimeoutError(f"{self.backend} did not return a result within {timeout:g} seconds.")
        try:
            reply = self.connection.recv()
        except EOFError as exc:
            raise RuntimeError(f"{self.backend} stopped unexpectedly. Check its stderr.") from exc
        if "error" in reply:
            raise RuntimeError(reply["error"])
        return reply

    def initialize(self, observation, target):
        """Initialize a new single-target sequence with an aligned image or point mask."""
        return self._estimate(observation, seed_mask(observation, target))

    def axial_surface_check(self, tolerance_m):
        """Inspect the worker's registered CAD once without consuming another frame."""
        if self.backend not in CAD_TRACKERS:
            raise ValueError("Axial tracking requires a registered CAD tracker.")
        return self._request(dict(axial_tolerance_m=float(tolerance_m)))

    def surface_mask(self, points_m, tolerance_m):
        """Query object-local XYZ points once in the worker that already owns the CAD."""
        if self.backend not in CAD_TRACKERS:
            raise ValueError("A surface query requires a registered CAD tracker.")
        reply = self._request(dict(surface_xyz=np.asarray(points_m, dtype=np.float32).tobytes(),
                                   tolerance_m=float(tolerance_m)))
        return np.frombuffer(reply["matched"], dtype=np.bool_)

    def update(self, observation, *, timeout=180.0):
        """Update last_status and return a pose or None. A timeout ends the stream."""
        return self._estimate(observation, None, timeout=timeout)

    def _estimate(self, obs, mask, *, timeout=180.0):
        """Transfer a calibrated RGB-D frame without pickling NumPy-specific objects."""
        if obs.rgb.dtype != np.uint8 or obs.rgb.shape != (*obs.depth_m.shape, 3):
            raise ValueError("Tracking requires aligned RGB8 and metric depth images.")
        reply = self._request(dict(
            stamp=int(obs.stamp_ns), frame=obs.frame, planning=obs.planning_frame,
            tf=obs.planning_from_camera.tolist(), intrinsics=obs.intrinsics.tolist(),
            shape=obs.depth_m.shape, rgb=obs.rgb.tobytes(),
            depth=obs.depth_m.astype(np.float32, copy=False).tobytes(),
            mask=None if mask is None else mask.tobytes(),
        ), timeout=timeout)
        self.last_status = TrackingStatus(**reply["status"])
        if "transform" not in reply:
            return None
        return TargetPose(obs.stamp_ns, obs.planning_frame, reply["reference"],
                          np.asarray(reply["transform"]))

    def finish(self):
        """Stop sending frames and let the GPU worker exit while the caller continues."""
        if self.process is not None:
            self.connection.close()

    def close(self):
        """Drop the socket and release the worker's model and CUDA context."""
        if self.process is not None:
            self.finish()
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            self.process = None

    def __exit__(self, exc_type, exc, tb):
        """Release the worker even when tracking or scoring raises."""
        self.close()


def load_backend(backend, settings, scratch):
    """Load matching upstream packages only inside their designated virtual environment."""
    import torch

    if not torch.cuda.is_available():
        raise RuntimeError("An NVIDIA CUDA device is required for tracking.")
    torch.manual_seed(0)
    np.random.seed(0)
    models = Path(os.environ["SHARED_ROOT"]) / ".cache/checkpoints"
    sam2 = Path(os.environ.get("SAM2_CHECKPOINT_DIR", models / "sam2")) / "sam2.1_hiera_small.pt"
    if backend in CAD_TRACKERS:
        from .foundationpose import FoundationPoseTracker, load_mesh, uv_mesh

        # Only visual registration uses UVs. Contact checks retain the original STL.
        spec = settings["mesh"]
        mesh = uv_mesh(spec["uv_path"]) if "uv_path" in spec else load_mesh(spec, settings["scene"])
        if backend == "m3t":
            from .m3t import M3TTracker

            return M3TTracker(settings, mesh, scratch, sam2)
        if backend == "foundationpose":
            return FoundationPoseTracker(settings, mesh, scratch, sam2)
    from .point2pose import Point2PoseTracker

    source = Path(os.environ["TRACKING_RUNTIME_DIR"]) / "point-to-pose"
    weights = Path(os.environ.get("QUADRUPEDSIM_MODEL_DIR", models / "quadrupedsim"))
    if backend == "point2pose_model":
        from .point2pose_model import Point2PoseModelTracker

        return Point2PoseModelTracker(settings, source, weights / "point2pose", sam2, scratch, mesh)
    return Point2PoseTracker(settings, source, weights / "point2pose", sam2, scratch)


def measure(tracker, packet):
    """Answer a surface query without advancing tracking, or estimate a new frame."""
    if "axial_tolerance_m" in packet:
        from .foundationpose import axial_surface_check

        return axial_surface_check(tracker.registration_mesh, packet["axial_tolerance_m"])
    if "surface_xyz" in packet:
        from .foundationpose import mesh_surface_mask

        points = np.frombuffer(packet["surface_xyz"], np.float32).reshape(-1, 3)
        matched = mesh_surface_mask(tracker.registration_mesh, points, packet["tolerance_m"])
        return {"matched": matched.tobytes()}

    h, w = packet["shape"]
    obs = Observation(
        np.frombuffer(packet["rgb"], np.uint8).reshape(h, w, 3).copy(),
        np.frombuffer(packet["depth"], np.float32).reshape(h, w).copy(),
        np.array(packet["intrinsics"]), packet["stamp"], packet["frame"],
        packet["planning"], np.array(packet["tf"]),
    )
    if packet["mask"] is None:
        pose = tracker.update(obs)
    else:
        mask = np.frombuffer(packet["mask"], np.bool_).reshape(h, w)
        pose = tracker.initialize(obs, TargetSelected(image_mask=mask))
    reply = {"status": asdict(tracker.last_status)}
    if pose is not None:
        reply.update(reference=pose.reference, transform=pose.planning_from_reference.tolist())
    return reply


def worker(connection, backend):
    """Run one isolated model until the parent releases the stream or inference fails."""
    with connection, tempfile.TemporaryDirectory(prefix="wrist-tracker-") as scratch:
        try:
            tracker = load_backend(backend, connection.recv(), scratch)
            connection.send({})
            while True:
                connection.send(measure(tracker, connection.recv()))
        except (EOFError, BrokenPipeError):
            return
        except Exception:
            connection.send({"error": traceback.format_exc()})


if __name__ == "__main__":
    worker(Connection(int(sys.argv[1])), sys.argv[2])
