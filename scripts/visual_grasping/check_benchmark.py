"""Verify benchmark resets and target visibility in MuJoCo without running inference."""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from PIL import Image

from src.visual_grasping.visual_grasping.configuration import camera_prompt
from src.visual_grasping.visual_grasping.evaluation.protocol import (
    layout_fingerprint, load_protocol, scene_path, session_prompt,
)
from src.visual_grasping.visual_grasping.evaluation.pick_place import (
    MODES, SAMPLING, configure, random_single_targets, reset_poses,
)


def validate_view(model, data, renderer, prompts, *, random=False, parked=()):
    """Check RGB-D availability and target visibility without generating any task input.

    Instance IDs are used only for offline verification. Only the unmarked RGB
    view and missing target names are returned. Sampled episodes never get
    replaced when a target is occluded.
    """
    renderer.update_scene(data, camera="wrist_camera")
    rgb = renderer.render().copy()
    renderer.enable_depth_rendering()
    depth = renderer.render()
    renderer.disable_depth_rendering()
    renderer.enable_segmentation_rendering()
    ids = renderer.render()
    renderer.disable_segmentation_rendering()
    geometries = ids[:, :, 0]
    rendered = (ids[:, :, 1] == mj.mjtObj.mjOBJ_GEOM) & (geometries >= 0)
    if parked:
        seen = np.unique(model.geom_bodyid[geometries[rendered]])
        for name in parked:
            if model.body(name).id in seen:
                raise ValueError(f"Parked object {name} is visible in the single-object view.")
    valid = rendered & np.isfinite(depth) & (depth > 0)
    visible = np.unique(model.geom_bodyid[geometries[valid]])
    hidden = []
    for name, target in prompts.items():
        if model.body(name).id not in visible:
            if random:
                hidden.append(name)
                continue
            raise ValueError(f"No visible surface with valid depth for {name}.")
        if "pixel_uv" not in target:
            continue
        u, v = target["pixel_uv"]
        if not (0 <= u < rgb.shape[1] and 0 <= v < rgb.shape[0]):
            raise ValueError(f"Pixel outside the wrist image for {name}.")
        geom, kind = ids[v, u]
        if (kind != mj.mjtObj.mjOBJ_GEOM or geom < 0 or model.geom_bodyid[geom] != model.body(name).id
                or not np.isfinite(depth[v, u]) or depth[v, u] <= 0):
            raise ValueError(f"Pixel ({u}, {v}) misses {name} or has invalid depth.")
    return rgb, hidden


def check_layout(spec, layout, repetitions, output, single=None):
    """Settle one layout from the same poses used by the batch runner and test its view."""
    path = scene_path(spec, layout)
    root = ET.parse(path).getroot()
    if root.get("model") != layout_fingerprint(spec, layout):
        raise ValueError(f"Rebuild stale layout {path}.")
    objects = spec["layouts"][layout]
    all_prompts = {k: camera_prompt(session_prompt(item["query"]), root)
                   for k, item in objects.items() if "query" in item}
    draws = (random_single_targets(spec, layout, repetitions)
             if spec["evaluation"]["mode"] == "random_single" else None)
    random = spec["evaluation"]["sampling"] == "random"
    model = mj.MjModel.from_xml_path(str(path))
    data = mj.MjData(model)
    width, height = model.cam_resolution[model.cam("wrist_camera").id]
    model.vis.global_.offwidth = max(model.vis.global_.offwidth, width)
    model.vis.global_.offheight = max(model.vis.global_.offheight, height)
    with mj.Renderer(model, height=int(height), width=int(width)) as renderer:
        for index in range(repetitions):
            isolated = draws[index] if draws is not None else single
            prompts = {isolated: all_prompts[isolated]} if isolated else all_prompts
            label = f"{layout}_{isolated}" if isolated else layout
            mj.mj_resetDataKeyframe(model, data, model.key("observe").id)
            initial = {}
            for name, (x, y, yaw, *z) in reset_poses(spec, layout, index, root, isolated).items():
                qpos = data.joint(name + "_free").qpos
                qpos[:2] = (x, y)
                if z:
                    qpos[2] = z[0]
                half = np.deg2rad(yaw) / 2
                qpos[3:] = (np.cos(half), 0, 0, np.sin(half))
                initial[name] = qpos[:3].copy()
            mj.mj_step(model, data, nstep=round(0.8 / model.opt.timestep))
            mj.mj_forward(model, data)
            drift = max(np.linalg.norm(data.body(k).xpos - p) for k, p in initial.items())
            if not np.isfinite(drift) or drift > 0.008:
                raise ValueError(f"Unstable reset for {layout}, repeat {index}: {drift:.5f} m.")
            parked = set(objects) - {isolated} if isolated else set()
            rgb, hidden = validate_view(model, data, renderer, prompts, random=random, parked=parked)
            if output is not None:
                output.mkdir(parents=True, exist_ok=True)
                Image.fromarray(rgb).save(output / f"{label}_{index:03d}.png")
            print(f"{label} / {index}: {len(prompts) - len(hidden)}/{len(prompts)} visible targets, "
                  f"max drift {1000 * drift:.2f} mm." + (f" Hidden: {', '.join(hidden)}" if hidden else ""))


def main():
    """Verify the nominal layouts or a reproducible series of perturbed resets."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--benchmark", help="Benchmark YAML stem. Defaults to both phase-one suites.")
    parser.add_argument("--repetitions", type=int, default=1, help="Number of initial layouts to verify.")
    parser.add_argument("--mode", choices=MODES, default="targeted")
    parser.add_argument("--sampling", choices=SAMPLING)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--target", help="Check only this object in single mode.")
    parser.add_argument("--output", type=Path, help="Optional directory for wrist RGB images.")
    args = parser.parse_args()
    if args.repetitions < 1:
        parser.error("Expected a positive --repetitions value.")
    if args.target and args.mode != "single":
        parser.error("--target requires --mode single.")
    names = ["robosuite_pick_place"]
    if args.mode == "targeted":
        names.append("gso_tabletop")
    for name in ([args.benchmark] if args.benchmark else names):
        spec = load_protocol(name)
        try:
            configure(spec, args.mode, args.sampling, args.seed, args.target)
        except ValueError as error:
            parser.error(str(error))
        for layout, objects in spec["layouts"].items():
            targets = [args.target] if args.target or args.mode != "single" else objects
            for single in targets:
                check_layout(spec, layout, args.repetitions, args.output, single)


if __name__ == "__main__":
    main()
