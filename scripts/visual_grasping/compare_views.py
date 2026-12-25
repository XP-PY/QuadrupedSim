"""Compare reachable Nova 5 wrist viewpoints on frozen multi-object placements."""

import argparse
from collections import Counter
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import yaml

from scripts.visual_grasping.compare_prompts import absent_frame
from visual_grasping.configuration import TABLETOP_DIR, load_config
from visual_grasping.evaluation.fixtures import SUITES, load_suite
from visual_grasping.evaluation.matrix import datasets
from visual_grasping.evaluation.metrics import mask_metrics
from visual_grasping.evaluation.protocol import scene_path
from visual_grasping.evaluation.replay import viewer
from visual_grasping.evaluation.reporting import group, write_json, write_rows
from visual_grasping.interfaces import TargetQuery
from visual_grasping.perception.target_selection import Sam3Selector


def arm_indices(model):
    """Return joint and actuator addresses in Nova 5 axis order."""
    axes = [f"joint{i}" for i in range(1, 7)]
    joints = [model.joint(axis).id for axis in axes]
    actuators = [model.actuator(axis + "_position").id for axis in axes]
    return model.jnt_qposadr[joints], model.jnt_range[joints].T, actuators


def viewpoints(model, center, angles, reference):
    """Orbit the wrist around a fixed support point with the camera mount unchanged.

    The angle describes the ray to the work area, not the optical axis. Rotating
    position and orientation together preserves both distance and image framing.
    Positive angles place the wrist on the negative Y side of the work area.

    Raises:
        ValueError: The six-axis arm cannot realize the requested camera pose.
    """
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, model.key("observe").id)
    addresses, bounds, _ = arm_indices(model)
    # Keep the original reference available after adopting a new benchmark pose.
    start = np.asarray(reference, dtype=float)
    data.qpos[addresses] = start
    mj.mj_forward(model, data)
    camera = data.cam("wrist_camera")
    position = camera.xpos.copy()
    axes = camera.xmat.reshape(3, 3).copy()
    radius = np.linalg.norm(center - position)
    ray = (center - position) / radius
    vertical = Rotation.align_vectors([0., 0., -1.], ray)[0]
    results = {}
    for angle in [None, *angles]:
        orbit = Rotation.identity() if angle is None else (
            Rotation.from_euler("x", angle, degrees=True) * vertical
        )
        desired = center - radius * orbit.apply(ray)
        orientation = orbit.as_matrix() @ axes

        def residual(q):
            """Balance camera position and orientation errors in the bounded IK solve."""
            data.qpos[addresses] = q
            mj.mj_kinematics(model, data)
            mj.mj_camlight(model, data)
            return np.r_[camera.xpos - desired, 0.2 * (camera.xmat.reshape(3, 3) - orientation).ravel()]

        q = start if angle is None else least_squares(residual, start, bounds=bounds, gtol=1e-11).x
        if np.linalg.norm(residual(q)) > 1e-6:
            raise ValueError(f"Unreachable wrist view at {angle} degrees.")
        name = "baseline" if angle is None else f"tilt_{angle}"
        results[name] = dict(
            joints_rad=q.tolist(), camera_m=desired.tolist(), center_m=center.tolist(),
            distance_m=float(radius), ray_deg=float(np.degrees(np.arccos(np.clip(-orbit.apply(ray)[2], -1, 1)))),
            optical_deg=float(np.degrees(np.arccos(np.clip(orientation[2, 2], -1, 1)))),
        )
    return results


def apply_view(review, pose):
    """Set arm state and hold targets, rejecting views with robot contacts."""
    m, d = review.model, review.data
    addresses, _, actuators = arm_indices(m)
    d.qpos[addresses] = d.ctrl[actuators] = pose["joints_rad"]
    mj.mj_forward(m, d)
    root = m.body_rootid[m.body("Link1").id]
    for contact in d.contact:
        if root in m.body_rootid[m.geom_bodyid[contact.geom]]:
            raise ValueError(f"Robot contact for {pose['joints_rad']}.")
    if not np.allclose(d.cam("wrist_camera").xpos, pose["camera_m"], atol=1e-6, rtol=0):
        raise ValueError("The wrist does not match the requested camera position.")


def evaluate_view(review, items, selector, args, key):
    """Predict from the shared RGB image, using simulator masks only for scoring."""
    frame = review.observation()
    masks = review.masks()
    image = "frames/{scene}_{layout}_{repeat}_{view}.png".format(**key)
    Image.fromarray(frame.rgb).save(args.output / image)
    for target, item in items.items():
        if "query" not in item:
            continue
        query = TargetQuery(**item["query"])
        text, ranked = selector.match(frame, query)
        score, mask = ranked[0] if ranked else (None, np.empty((0, 0), dtype=bool))
        metrics = mask_metrics(mask, masks[target])
        outcome = "pass" if metrics["mask_pass"] else ("low_iou" if ranked else "miss")
        negative = None
        if args.absent:
            _, matches = selector.match(absent_frame(review, target), query)
            negative = bool(matches)
        yield dict(**key, target=target, image=image, text=text, candidates=len(ranked),
                   score=score, outcome=outcome, **metrics, false_positive=negative)


def summarize(rows):
    """Report paired gains and losses relative to the configured observation pose."""
    totals = []
    for scene, subset in [("all", rows), *group(rows, "scene").items()]:
        views = group(subset, "view")
        baseline = views["baseline"]
        for view, samples in views.items():
            counts = Counter(row["outcome"] for row in samples)
            matches = list(zip(baseline, samples, strict=True))
            totals.append(dict(
                scene=scene, view=view, total=len(samples), passed=counts["pass"], miss=counts["miss"],
                low_iou=counts["low_iou"], invisible=sum(not row["visible_pixels"] for row in samples),
                gained=sum(not a["mask_pass"] and b["mask_pass"] for a, b in matches),
                lost=sum(a["mask_pass"] and not b["mask_pass"] for a, b in matches),
                absent=sum(row["false_positive"] is not None for row in samples),
                false_positive=sum(bool(row["false_positive"]) for row in samples),
            ))
    return totals


def main():
    """Run the fixed-prompt viewpoint comparison with the existing SAM 3 service."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", choices=("preset_texture_v1", "variation_v1"), required=True)
    # At zero bracket pitch the arm cannot reach the 45-degree PickPlace view.
    parser.add_argument("--angles", nargs="+", type=int, default=[0, 15, 30],
                        help="View angles from vertical in degrees. Positive angles place the wrist on the negative Y side.")
    parser.add_argument("--absent", action="store_true", help="Repeat each query with its target removed.")
    parser.add_argument("--output", type=Path, required=True, help="New comparison directory.")
    args = parser.parse_args()
    if len(set(args.angles)) != len(args.angles) or any(abs(a) >= 90 for a in args.angles):
        parser.error("Use distinct angles between -90 and 90 degrees, excluding the endpoints.")
    selector = Sam3Selector(load_config(SUITES.parent.parent / "tabletop.yaml"))
    suite = dict(load_suite(args.suite), prompt_profile="wrist_v1", prompt_fallback=True)
    sets = datasets(suite)
    (args.output / "frames").mkdir(parents=True, exist_ok=False)
    rows = []
    tabletop = yaml.safe_load((TABLETOP_DIR / "config.yaml").read_text(encoding="utf-8"))
    settings = dict(suite=args.suite, threshold=selector.threshold, prompt_fallback="wrist_v1", poses={})
    for scene, (spec, layouts) in sets.items():
        for layout, placements in layouts.items():
            with viewer(scene_path(spec, layout)) as review:
                if "arena" in spec:
                    mj.mj_forward(review.model, review.data)
                    center = np.r_[review.data.body("bin1").xpos[:2], 0.]
                    reference = spec["arena"]["observe_rad"]
                else:
                    center = np.r_[np.mean(spec["evaluation"]["random_bounds_m"], axis=0), 0.]
                    center[0] += spec.get("base_setback_m", 0.0)
                    reference = tabletop["benchmark_observe_rad"]
                poses = viewpoints(review.model, center, args.angles, reference)
                settings["poses"][scene] = poses
                write_json(args.output / "views.json", settings)
                for repeat, placement in enumerate(placements):
                    # Settle once. No physics steps occur while switching viewpoints.
                    review.settle(placement)
                    for name, pose in poses.items():
                        apply_view(review, pose)
                        key = dict(scene=scene, layout=layout, repeat=repeat, view=name)
                        rows.extend(evaluate_view(review, spec["layouts"][layout], selector, args, key))
                    write_rows(args.output / "queries.csv", rows)
                    totals = summarize(rows)
                    write_rows(args.output / "summary.csv", totals)
                    print(scene, layout, repeat, {r["view"]: r["passed"] for r in totals if r["scene"] == "all"},
                          flush=True)


if __name__ == "__main__":
    main()
