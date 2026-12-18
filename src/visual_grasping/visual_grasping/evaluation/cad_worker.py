"""Replay isolated registration pairs in the FoundationPose environment."""

from dataclasses import replace
import json
import logging
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np

from ..interfaces import Observation, TargetSelected
from ..perception.target_tracking.foundationpose import load_mesh, uv_mesh
from ..perception.target_tracking.mask_verification import MaskVerifier
from ..perception.target_tracking.runtime import load_backend


def read_seed(path):
    """Load only the observed image, camera calibration and selected pixels."""
    with np.load(path) as data:
        obs = Observation(data["rgb"], data["depth_m"], data["intrinsics"], int(data["stamp_ns"]),
                          str(data["frame"]), str(data["planning_frame"]), data["planning_from_camera"])
        # A CAD-refined mask would leak the previous pose into registration.
        key = "registration_image_mask" if "registration_image_mask" in data else "target_image_mask"
        return obs, TargetSelected(image_mask=data[key])


def register(tracker, obs, target):
    """Keep expected initialization failures as explicit negative results."""
    try:
        first = tracker.initialize(obs, target)
    except RuntimeError as exc:
        if str(exc) not in ("Initial CAD projection disagrees with the selected mask.",
                            "FoundationPose could not register the target with valid depth.",
                            "Insufficient valid depth in the initial selection."):
            raise
        return {"failure": str(exc)}
    return {"pose": first.planning_from_reference.tolist()}


def measure(tracker, path):
    """Register one seed, then test one static update with the normal mask checks."""
    obs, target = read_seed(path)
    result = register(tracker, obs, target)
    if "failure" in result:
        return result
    iou = MaskVerifier.overlap(tracker.estimator, obs, target.image_mask)
    later = tracker.update(replace(obs, stamp_ns=obs.stamp_ns + 150_000_000))
    return {**result, "iou": float(iou),
            "update": None if later is None else later.planning_from_reference.tolist(),
            "update_iou": tracker.last_status.mask_iou}


def replay(folder, destination):
    """Reuse network weights, resetting the upstream object and mask for each trial."""
    # The upstream INFO logs include all pose hypotheses for every frame.
    logging.disable(logging.INFO)
    jobs = json.loads((folder / "jobs.json").read_text(encoding="utf-8"))
    tracker = None
    with TemporaryDirectory() as scratch, destination.open("x", encoding="utf-8") as stream:
        for job in jobs:
            name = job["mesh"]
            spec = {"path": job["stl"]}
            if tracker is None:
                settings = dict(job["settings"], mesh=spec, scene="")
                tracker = load_backend("foundationpose", settings, scratch)
            previous = None
            for variant in job["variants"]:
                mesh = (load_mesh(spec, "") if variant == "stl"
                        else uv_mesh(folder / f"{name}.npz", flat=variant == "flat"))
                # The upstream diameter calculation samples up to 10,000 vertices.
                np.random.seed(0)
                estimator = tracker.estimator
                estimator.reset_object(mesh.vertices, mesh.vertex_normals, mesh=mesh)
                tensors = estimator.mesh_tensors
                if variant == "flat":
                    previous = tensors
                if variant == "texture":
                    for key in ("pos", "faces", "vnormals", "uv", "uv_idx"):
                        if not previous[key].equal(tensors[key]):
                            raise ValueError(f"Mismatched geometry for {name}: {key}")
                    if previous["tex"].equal(tensors["tex"]):
                        raise ValueError(f"Texture is unchanged for {name}.")
                for case, path in job["inputs"].items():
                    result = measure(tracker, path)
                    row = dict(case=case, variant=variant, **result)
                    print(json.dumps(row, allow_nan=False), file=stream, flush=True)
                print(f"Completed {name} {variant}, inputs={len(job['inputs'])}", flush=True)


if __name__ == "__main__":
    replay(Path(sys.argv[1]), Path(sys.argv[2]))
