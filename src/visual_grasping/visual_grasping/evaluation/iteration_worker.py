"""Compare upstream refinement counts using identical observations and seed poses."""

from dataclasses import asdict, replace
import json
import logging
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from time import perf_counter

import numpy as np
import torch

from .cad_worker import read_seed, register
from ..perception.target_tracking import seed_mask
from ..perception.target_tracking.foundationpose import load_mesh, uv_mesh
from ..perception.target_tracking.runtime import load_backend


def timed(operation, *args):
    """Measure wall time including CUDA work but excluding the input file read."""
    torch.cuda.synchronize()
    start = perf_counter()
    result = operation(*args)
    torch.cuda.synchronize()
    return result, 1000 * (perf_counter() - start)


def run_case(tracker, job, obs, target, frames):
    """Reset both pose and video state for every branch of a fixed camera path."""
    tests = {}
    # Run the shared registration last so all tracking branches start from
    # exactly the same centered pose, without an extra global search.
    base = job["settings"]["register_iterations"]
    for steps in sorted(job["register"], key=lambda k: k == base):
        tracker.register_steps = steps
        result, elapsed = timed(register, tracker, obs, target)
        tests[steps] = dict(result, ms=elapsed)
    updates = {}
    if not frames or "failure" in tests[base]:
        return dict(registrations=tests, updates=updates)
    initial = tracker.estimator.pose_last.clone()
    mask = seed_mask(obs, target)
    for steps in job["track"]:
        tracker.estimator.pose_last = initial.clone()
        tracker.verifier.initialize(obs.rgb, mask)
        tracker.begin(obs)
        tracker.track_steps = steps
        updates[steps] = []
        for frame in frames:
            pose, elapsed = timed(tracker.update, frame)
            matrix = None if pose is None else pose.planning_from_reference.tolist()
            updates[steps].append(dict(stamp_ns=frame.stamp_ns, ms=elapsed, pose=matrix,
                                       **asdict(tracker.last_status)))
    return dict(registrations=tests, updates=updates)


def replay(folder, destination):
    """Warm the networks once and load each recorded mesh with the production settings."""
    logging.disable(logging.INFO)
    jobs = json.loads((folder / "jobs.json").read_text(encoding="utf-8"))
    tracker = None
    with TemporaryDirectory() as scratch, destination.open("x", encoding="utf-8") as stream:
        for job in jobs:
            spec = job["mesh"]
            obs, target = read_seed(job["path"])
            frames = []
            with np.load(folder / (job["case"] + ".npz")) as data:
                for rgb, depth, tf, stamp in zip(data["rgb"], data["depth"], data["tf"], data["stamp"], strict=True):
                    frames.append(replace(obs, rgb=rgb, depth_m=depth, planning_from_camera=tf, stamp_ns=int(stamp)))
            if tracker is None:
                tracker = load_backend("foundationpose", dict(job["settings"], mesh=spec, scene=""), scratch)
                # Importing the upstream Utils module reloads logging.
                logging.disable(logging.INFO)
                if "failure" not in register(tracker, obs, target) and frames:
                    tracker.update(frames[0])
            else:
                mesh = uv_mesh(spec["uv_path"]) if "uv_path" in spec else load_mesh(spec, "")
                np.random.seed(0)
                tracker.estimator.reset_object(mesh.vertices, mesh.vertex_normals, mesh=mesh)
            result = run_case(tracker, job, obs, target, frames)
            print(json.dumps(dict(case=job["case"], **result), allow_nan=False), file=stream, flush=True)
            print(f"Completed {job['case']} {job['target']}, frames={len(frames)}", flush=True)


if __name__ == "__main__":
    replay(Path(sys.argv[1]), Path(sys.argv[2]))
