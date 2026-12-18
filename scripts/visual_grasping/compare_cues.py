"""Diagnose SAM 3 text selection against a privileged foreground click on identical RGB frames."""

import argparse
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt
import yaml

from scripts.visual_grasping.compare_prompts import probe, recorded, scenes
from visual_grasping.configuration import load_config
from visual_grasping.evaluation.fixtures import SUITES, load_suite
from visual_grasping.evaluation.matrix import datasets
from visual_grasping.evaluation.metrics import mask_metrics
from visual_grasping.evaluation.protocol import PROMPTS
from visual_grasping.evaluation.reporting import group, write_json, write_rows
from visual_grasping.interfaces import TargetQuery
from visual_grasping.perception.target_selection import Sam3Selector


def interior_pixel(mask):
    """Choose the visible pixel farthest from the boundary, counting image edges as background."""
    if not mask.any():
        raise ValueError("A foreground click requires at least one visible target pixel.")
    distance = distance_transform_edt(np.pad(mask, 1))[1:-1, 1:-1]
    v, u = np.unravel_index(distance.argmax(), mask.shape)
    return int(u), int(v)


def outcome(found, passed, absent=False):
    """Distinguish an empty response from selection of a wrong or poorly segmented object."""
    if absent:
        return "false_positive" if found else "rejected"
    if not found:
        return "miss"
    return "pass" if passed else "low_iou"


def compare(selector, case, frame, truth, threshold):
    """Score both text cutoffs before using any ground truth to supply the diagnostic click."""
    primary = probe(selector, frame, truth, case["original"])
    relaxed = primary
    # SAM 3 filters on score > threshold before returning the masks. Reuse
    # the top prediction, but decide on fallback independently at each cutoff.
    standard = primary if primary["candidates"] and primary["score"] > threshold else None
    if not standard and case.get("fallback"):
        alternate = probe(selector, frame, truth, case["fallback"])
        if not primary["candidates"]:
            relaxed = alternate
        if alternate["candidates"] and alternate["score"] > threshold:
            standard = alternate
    row = dict(**case, visible_pixels=int(truth.sum()))
    for key, result in (("text", standard), ("relaxed", relaxed)):
        found = result is not None and result["candidates"] > 0
        row[key + "_phrase"] = result["text"] if found else None
        row[key + "_score"] = result["score"] if found else None
        row[key + "_iou"] = result["mask_iou"] if found else None
        row[key + "_outcome"] = outcome(found, found and result["mask_pass"], case["absent"])
    if case["absent"]:
        return row
    point = interior_pixel(truth)
    _, ranked = selector.match(frame, TargetQuery(pixel_uv=point))
    score, mask = ranked[0] if ranked else (None, np.empty(0, dtype=bool))
    metrics = mask_metrics(mask, truth)
    return dict(row, u=point[0], v=point[1], point_score=score, point_iou=metrics["mask_iou"],
                point_outcome=outcome(bool(ranked), metrics["mask_pass"]))


def summarize(rows):
    """Count paired changes and keep absent-target controls out of the recall denominator."""
    positives = [r for r in rows if not r["absent"]]
    result = dict(positive=len(positives), absent=len(rows) - len(positives))
    # A fallback can only occur after an empty primary response.
    result["original_pass"] = sum(r["text_outcome"] == "pass" and r["text_phrase"] == r["original"]
                                  for r in positives)
    result["original_false_positive"] = sum(r["absent"] and r["text_phrase"] == r["original"] for r in rows)
    for cue in ("text", "relaxed", "point"):
        key = cue + "_outcome"
        for outcome in ("pass", "miss", "low_iou"):
            result[cue + "_" + outcome] = sum(r[key] == outcome for r in positives)
        if cue != "point":
            result[cue + "_false_positive"] = sum(r[key] == "false_positive" for r in rows)
        if cue != "text":
            result[cue + "_gained"] = sum(r["text_outcome"] != "pass" and r[key] == "pass" for r in positives)
            result[cue + "_lost"] = sum(r["text_outcome"] == "pass" and r[key] != "pass" for r in positives)
    return result


def main():
    """Compare frozen placements or replay the exact selection frames of a recorded suite."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recordings", type=Path, help="Replay a completed suite instead of variation_v1.")
    parser.add_argument("--output", type=Path, required=True, help="New diagnostic output directory.")
    parser.add_argument("--relaxed", type=float, default=0.25, help="Lower text threshold for diagnosis only.")
    args = parser.parse_args()
    config = load_config(SUITES.parent.parent / "tabletop.yaml")
    threshold = Sam3Selector(config).threshold
    if not 0 < args.relaxed < threshold:
        parser.error("Use a positive diagnostic threshold below the configured text threshold.")
    selector = Sam3Selector(dict(config, sam3_confidence_threshold=args.relaxed))
    suite = dict(load_suite("variation_v1"), prompt_profile="wrist_v1", prompt_fallback=True)
    sets = datasets(suite)
    frames = (recorded(args.recordings, sets) if args.recordings
              else scenes(sets, negatives=max(suite["benchmarks"].values())))
    args.output.mkdir(parents=True, exist_ok=False)
    rows = []
    alternatives = []
    if args.recordings:
        phrases = yaml.safe_load((PROMPTS / "candidates.yaml").read_text(encoding="utf-8"))
        standard = Sam3Selector(config)
    for case, frame, truth in frames:
        rows.append(compare(selector, case, frame, truth, threshold))
        # Report every predefined alternative separately. Never use IoU to
        # pick a phrase or count an extra attempt as a benchmark success.
        if args.recordings and rows[-1]["text_outcome"] == "miss":
            for phrase in phrases[case["scene"]].get(case["target"], []):
                if phrase not in (case["original"], case.get("fallback")):
                    alternatives.append({**case, **probe(standard, frame, truth, phrase)})
        if len(rows) % 40 == 0:
            print(f"Scored {len(rows)} queries.", flush=True)
    if alternatives:
        write_rows(args.output / "alternatives.csv", alternatives)
    write_rows(args.output / "queries.csv", rows)
    write_rows(args.output / "per_target.csv", [
        dict(scene=scene, target=target, **summarize(items))
        for scene, cases in group(rows, "scene").items()
        for target, items in group(cases, "target").items()
    ])
    totals = {scene: summarize(items) for scene, items in group(rows, "scene").items()}
    totals["all"] = summarize(rows)
    write_json(args.output / "summary.json", dict(source="recorded" if args.recordings else "variation_v1",
               threshold=threshold, relaxed=args.relaxed, results=totals))
    print(totals["all"])


if __name__ == "__main__":
    main()
