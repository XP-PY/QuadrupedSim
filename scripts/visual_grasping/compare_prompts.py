#!/usr/bin/env python3
"""Compare text prompts and single-instance policies on the same SAM 3 predictions."""

import argparse
from collections import Counter
import csv
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml

from visual_grasping.configuration import load_config
from visual_grasping.evaluation.fixtures import SUITES, freeze_cases, load_suite
from visual_grasping.evaluation.matrix import datasets
from visual_grasping.evaluation.metrics import mask_metrics
from visual_grasping.evaluation.protocol import PROMPTS, scene_path
from visual_grasping.evaluation.replay import viewer
from visual_grasping.evaluation.reporting import group, write_json, write_rows
from visual_grasping.interfaces import TargetQuery
from visual_grasping.perception.target_selection import Sam3Selector


def absent_frame(review, target):
    """Render the settled scene without one body, then restore it before the next query."""
    position = review.data.joint(target + "_free").qpos
    height = position[2]
    try:
        position[2] = -2.0
        mj.mj_forward(review.model, review.data)
        if review.masks()[target].any():
            raise ValueError(f"Failed to remove {target} from the camera view.")
        return review.observation()
    finally:
        position[2] = height
        mj.mj_forward(review.model, review.data)


def probe(selector, frame, truth, text):
    """Score the top prediction after inference. No simulator state enters selection."""
    _, ranked = selector.match(frame, TargetQuery(text=text))
    mask = ranked[0][1] if ranked else np.empty((0, 0), dtype=bool)
    return dict(text=text, candidates=len(ranked), score=ranked[0][0] if ranked else None,
                **mask_metrics(mask, truth))


def text_cues(query):
    """Preserve both phrases for replay and reject spatial cues in text baselines."""
    if "text" not in query or set(query) - {"text", "fallback_text"}:
        raise ValueError("This comparison requires text-only queries.")
    cues = dict(original=query["text"])
    if query.get("fallback_text"):
        cues["fallback"] = query["fallback_text"]
    return cues


def scenes(sets, negatives):
    """Yield matched positive and target-absent frames with all other objects in place."""
    for scene, (spec, layouts) in sets.items():
        for layout, placements in layouts.items():
            print(f"Rendering {scene}/{layout}", flush=True)
            with viewer(scene_path(spec, layout)) as review:
                for repeat, poses in enumerate(placements):
                    review.settle(poses)
                    frame = review.observation()
                    masks = review.masks()
                    for name, item in spec["layouts"][layout].items():
                        if "query" not in item:
                            continue
                        case = dict(scene=scene, layout=layout, repeat=repeat, target=name,
                                    **text_cues(item["query"]), absent=False)
                        yield case, frame, masks[name]
                        if repeat < negatives:
                            yield dict(case, absent=True), absent_frame(review, name), np.zeros_like(masks[name])


def calibrate(selector, output):
    """Screen alternatives on six fresh placements and two negative controls per target."""
    suite = load_suite("variation_v1")
    sets = datasets(suite)
    suite["seed"] = 20261218
    suite["benchmarks"] = dict.fromkeys(sets, 6)
    frozen = freeze_cases(suite)
    write_json(output / "placements.json", frozen)
    calibration = {name: (spec, frozen["benchmarks"][name]["layouts"]) for name, (spec, _) in sets.items()}
    choices = yaml.safe_load((PROMPTS / "candidates.yaml").read_text(encoding="utf-8"))
    rows = []
    for case, frame, truth in scenes(calibration, negatives=2):
        options = choices[case["scene"]].get(case["target"], [])
        for text in [case["original"], *options]:
            rows.append({**case, **probe(selector, frame, truth, text)})
    write_rows(output / "calibration.csv", rows)
    summary = []
    profile = {}
    for scene, items in group(rows, "scene").items():
        profile[scene] = {}
        for name, trials in group(items, "target").items():
            scores = []
            for text, samples in group(trials, "text").items():
                passed = sum(r["mask_pass"] for r in samples)
                wrong = sum(bool(r["candidates"]) and not r["mask_pass"] and not r["absent"] for r in samples)
                false = sum(bool(r["candidates"]) and r["absent"] for r in samples)
                scores.append(dict(scene=scene, target=name, text=text, passed=passed, wrong=wrong, false=false))
            baseline = scores[0]
            eligible = [s for s in scores if s["wrong"] <= baseline["wrong"] and s["false"] <= baseline["false"]]
            # Prefer the original on ties. Never trade extra calibration errors for recall.
            best = max(eligible, key=lambda s: (s["passed"], -s["wrong"], -s["false"]))
            if best != baseline:
                profile[scene][name] = best["text"]
            summary.extend(dict(s, selected=s == best) for s in scores)
    write_rows(output / "candidates.csv", summary)
    (output / "profile.yaml").write_text(yaml.safe_dump(profile, sort_keys=False), encoding="utf-8")


def recorded(root, sets):
    """Pair saved task RGB frames with time-aligned masks from the same simulation."""
    with (root / "attempts.csv").open(encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    for scene, items in group(rows, "scene").items():
        for layout, trials in group(items, "layout").items():
            path = scene_path(sets[scene][0], layout)
            if {row["scene_sha256"] for row in trials} != {sha256(path.read_bytes()).hexdigest()}:
                raise ValueError(f"Restore the recorded scene XML for {scene}/{layout} before replay.")
            with viewer(path) as review:
                for row in trials:
                    directory = root / row["directory"]
                    result = json.loads((directory / "evaluation.json").read_text(encoding="utf-8"))
                    case = dict(scene=scene, layout=layout, repeat=int(row["repeat"]), target=row["target"],
                                **text_cues(result["query"]), absent=False, case_id=row["case_id"],
                                directory=row["directory"])
                    with np.load(directory / "reference.npz") as state, np.load(directory / "selection.npz") as obs:
                        review.restore(dict(state), float(obs["stamp_ns"]) / 1e9)
                        frame = review.observation()
                        if not np.allclose(obs["planning_from_camera"], frame.planning_from_camera, atol=1e-4):
                            raise ValueError(f"Camera pose mismatch for {directory}.")
                        yield case, replace(frame, rgb=obs["rgb"]), review.masks()[row["target"]]


def compare(selector, frames, profiles, source):
    """Reuse identical predictions across policies and unchanged phrases."""
    rows = []
    for case, frame, truth in frames:
        layout = profiles[case["scene"]][0]["layouts"][case["layout"]]
        text = layout[case["target"]]["query"]["text"]
        predictions = {p: probe(selector, frame, truth, p) for p in dict.fromkeys([case["original"], text])}
        fallback = case["original"] if predictions[case["original"]]["candidates"] else text
        for label, phrase in (("original", case["original"]), ("profile", text), ("fallback", fallback)):
            prediction = predictions[phrase]
            count = prediction["candidates"]
            for policy in ("unique", "highest_score"):
                if not count:
                    outcome = "rejected" if case["absent"] else "miss"
                elif count > 1 and policy == "unique":
                    outcome = "rejected" if case["absent"] else "ambiguous"
                elif case["absent"]:
                    outcome = "false_positive"
                else:
                    outcome = "pass" if prediction["mask_pass"] else "low_iou"
                rows.append(dict(**case, source="absent" if case["absent"] else source, prompts=label,
                                 policy=policy, outcome=outcome, text=phrase, candidates=count,
                                 top_score=prediction["score"], top_iou=prediction["mask_iou"],
                                 visible_pixels=prediction["visible_pixels"]))
    return rows


def evaluate(selector, output, profile, recordings):
    """Compare four conditions on frozen scenes, matched negatives and optional task frames."""
    suite = load_suite("variation_v1")
    sets = datasets(suite)
    profiles = datasets(dict(suite, prompt_profile=profile))
    rows = compare(selector, scenes(sets, negatives=10), profiles, "variation_v1")
    write_rows(output / "queries.csv", rows)
    if recordings:
        rows.extend(compare(selector, recorded(recordings, sets), profiles, "recorded"))
        write_rows(output / "queries.csv", rows)
    summary = []
    for source, cases in group(rows, "source").items():
        for label, trials in group(cases, "prompts").items():
            for policy, samples in group(trials, "policy").items():
                counts = Counter(r["outcome"] for r in samples)
                record = dict(source=source, prompts=label, policy=policy, total=len(samples),
                              retries=sum(label == "fallback" and r["original"] != r["text"] for r in samples),
                              multiple=sum(r["candidates"] > 1 for r in samples), **counts)
                summary.append(record)
                print(record, flush=True)
    write_json(output / "summary.json", dict(profile=profile, threshold=selector.threshold, results=summary))


def main():
    """Run independent prompt calibration or the held-out paired comparison."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="New directory for the comparison.")
    actions = parser.add_mutually_exclusive_group(required=True)
    actions.add_argument("--calibrate", action="store_true", help="Screen candidates on separate placements.")
    actions.add_argument("--prompt-profile", help="Compare this prompt profile with the original queries.")
    parser.add_argument("--recordings", type=Path, help="Also replay saved selection frames from a physical suite.")
    args = parser.parse_args()
    if args.calibrate and args.recordings:
        parser.error("Calibration never reads evaluation recordings.")
    selector = Sam3Selector(load_config(SUITES.parent.parent / "tabletop.yaml"))
    if selector.threshold != 0.5:
        parser.error("This comparison requires the original SAM 3 threshold of 0.5.")
    args.output.mkdir(parents=True, exist_ok=False)
    if args.calibrate:
        calibrate(selector, args.output)
    else:
        evaluate(selector, args.output, args.prompt_profile, args.recordings)


if __name__ == "__main__":
    main()
