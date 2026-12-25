"""Correct a MoveIt approach with cuRobo for either direct or MPC execution."""

from contextlib import contextmanager
import json
import os
from pathlib import Path
import socket
import subprocess
import time

from moveit_msgs.srv import GetPlanningScene
import numpy as np
from scipy.spatial.transform import Rotation

from ...path import path_model
from ...planner import TARGET, translated
from ...ros_calls import service
from ..feedback import pose_error
from ..mpc import Reference, ReplanRequired, collision_samples


def matrix(pose):
    """Convert a ROS geometry pose to a rigid transform."""
    p, q = pose.position, pose.orientation
    result = translated([p.x, p.y, p.z])
    result[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    return result


def cuboid(transform, dimensions):
    """Return the cuRobo scene representation with a scalar-first quaternion."""
    quaternion = Rotation.from_matrix(transform[:3, :3]).as_quat()
    return dict(pose=transform[:3, 3].tolist() + quaternion[[3, 0, 1, 2]].tolist(),
                dims=list(dimensions))


def target_box(pick):
    """Use the registered CAD bounds in object axes, keeping full meshes in MoveIt."""
    if pick.mesh is None:
        return translated(pick.center_m), pick.size_m
    vertices = pick.mesh.vertices
    lower, upper = vertices.min(axis=0), vertices.max(axis=0)
    return pick.mesh.supported_pose() @ translated((lower + upper) / 2), upper - lower


def scene_boxes(scene, frame, pick):
    """Transfer all static boxes from the planning scene and add a movable target."""
    boxes = {"target": cuboid(*target_box(pick))}
    for obj in scene.world.collision_objects:
        if obj.id == TARGET:
            continue
        if (obj.header.frame_id != frame or obj.meshes or obj.planes or not obj.primitives
                or len(obj.primitive_poses) != len(obj.primitives)):
            raise ValueError(f"Unsupported cuRobo obstacle {obj.id} in {obj.header.frame_id}.")
        for i, (shape, local) in enumerate(zip(obj.primitives, obj.primitive_poses)):
            if shape.type != shape.BOX:
                raise ValueError(f"Expected box geometry for {obj.id}.")
            boxes[f"{obj.id}_{i}"] = cuboid(matrix(obj.pose) @ matrix(local), shape.dimensions)
    if len(boxes) == 1:
        raise ValueError("Missing MoveIt support geometry.")
    return boxes


@contextmanager
def worker():
    """Launch a private GPU process and close the socket on all exit paths."""
    workspace = Path(os.environ.get("SHARED_ROOT") or Path.cwd().parent)
    root = Path(os.environ.get("CUROBO_RUNTIME_DIR") or workspace / ".cache/quadrupedsim/curobo")
    python = root / "runtime312/bin/python"
    if not python.is_file():
        raise RuntimeError("Run bash scripts/visual_grasping/setup_curobo.sh first.")
    env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH")}
    env["TORCHINDUCTOR_COMPILE_THREADS"] = "1"
    parent, child = socket.socketpair()
    with parent, child:
        command = [python, Path(__file__).with_name("worker.py"), str(child.fileno()), root / "spheres"]
        process = subprocess.Popen(command, env=env, pass_fds=(child.fileno(),))
        child.close()
        try:
            with parent.makefile("rb") as reader:
                def request(payload, timeout=2.0):
                    """Exchange a single request. A timeout invalidates the stream."""
                    parent.settimeout(timeout)
                    parent.sendall(json.dumps(payload, allow_nan=False).encode() + b"\n")
                    response = reader.readline()
                    if not response:
                        raise RuntimeError("cuRobo worker exited before replying.")
                    result = json.loads(response)
                    if "error" in result:
                        raise RuntimeError(f"cuRobo worker failed: {result['error']}")
                    return result

                yield request
        finally:
            parent.close()
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def validate_path(result, model, measured, opening, delta, flange, flange_from_tcp):
    """Reject stale starts, flipped branches, wrong endpoints and unsafe sampled paths."""
    if "failure" in result:
        raise ReplanRequired(f"cuRobo {result['failure']} failed.")
    q = np.asarray(result["q"], dtype=float)
    dt = float(result["dt"])
    if (not np.isfinite(dt) or not 0 < dt <= .2 or q.ndim != 2 or q.shape[1] != 6
            or len(q) < 2 or not np.isfinite(q).all()):
        raise ReplanRequired("Invalid cuRobo trajectory.")
    if np.max(np.abs(q[0] - measured)) > 1e-4 or np.max(np.ptp(q, axis=0)) > np.pi:
        raise ReplanRequired("cuRobo start or joint sweep is invalid.")
    endpoint = model.forward(q[-1:])[0] @ flange_from_tcp
    distance, angle = pose_error(endpoint, flange @ flange_from_tcp)
    if distance > .0015 or angle > 1.:
        raise ReplanRequired("cuRobo endpoint disagrees with the requested TCP.")
    samples = collision_samples(measured, q[1:])
    if not model.valid_horizon(samples, opening, delta):
        raise ReplanRequired("MoveIt rejected the corrected cuRobo path.")
    return Reference.from_samples(q, dt), dict(samples=len(samples), error_mm=1000 * distance, error_deg=angle)


class Retargeter:
    """Replace a remaining joint reference only after a full-path check."""

    def __init__(self, ctx, feedback, request):
        """Warm GPU kernels at rest, discarding all warm-up commands."""
        self.request = request
        planner = ctx.planner
        self.model = path_model(planner)
        names = self.model.names()
        state = planner.state().joint_state
        q = [state.position[state.name.index(name)] for name in names]
        scene = service(planner.node, planner.get_service, GetPlanningScene.Request()).scene
        boxes = scene_boxes(scene, planner.frame, ctx.pick)
        start = time.monotonic()
        setup = request(dict(urdf=planner.path_urdf, srdf=planner.path_srdf, boxes=boxes,
                             names=names, q=q), timeout=120)
        if not np.allclose(setup["fk"], self.model.forward(np.array([q]))[0], atol=1e-5, rtol=0):
            raise RuntimeError("cuRobo and MoveIt disagree on the current flange pose.")
        self.horizon = setup["horizon"]
        reference = Reference(ctx.initial_plan[0], names, q)
        result = self.solve(reference, 0., q, np.zeros(6), planner.flange_pose(ctx.pick.pregrasp),
                            target_box(ctx.pick)[0], timeout=120)
        self.log = feedback.log["curobo"] = dict(
            spheres=setup["spheres"], boxes=len(boxes), startup_s=round(time.monotonic() - start, 3),
            warmup_failure=result.get("failure"), corrections=[],
        )

    def solve(self, reference, progress, q, speed, goal, target, timeout=2.):
        """Seed the optimizer with the unexecuted portion of the timed joint path."""
        times = np.linspace(progress, reference.duration, self.horizon)
        seed = np.array(reference.path(times[None, :])).T.copy()
        seed[0] = q
        return self.request(dict(q=list(q), v=list(speed), seed=seed.tolist(), goal=goal.tolist(),
                                 target=target.tolist()), timeout=timeout)

    def correct(self, loop, current, measured, speed, opening):
        """Check the new reference against the same MoveIt snapshot used for control."""
        started = time.monotonic()
        goal = loop.ctx.planner.flange_pose(loop.goal)
        record = dict(stamp_ns=loop.stamp, goal_tcp=loop.goal.tolist(), accepted=False)
        self.log["corrections"].append(record)
        try:
            reply = self.solve(loop.reference, loop.progress, measured, speed, goal, target_box(current)[0])
            record["gpu_worker_ms"] = reply["ms"]
            ref, metrics = validate_path(reply, self.model, measured, opening, loop.delta,
                                         goal, loop.ctx.planner.flange_from_tcp)
            record.update(metrics, accepted=True)
            return ref
        except ReplanRequired as exc:
            record["reason"] = str(exc)
            raise
        finally:
            record["elapsed_ms"] = round(1000 * (time.monotonic() - started), 3)
