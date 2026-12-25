"""Compare enforced and diagnostic SAM 2.1 checks on matched CAD tracking trials."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
import yaml

from visual_grasping.evaluation.metrics import pose_error, reference_pose
from visual_grasping.evaluation.reporting import write_rows


def attempt_rows(root):
    """Read a suite or one benchmark directory per target without pooling other runs."""
    suite = root / "attempts.csv"
    if suite.is_file():
        with suite.open(encoding="utf-8", newline="") as stream:
            yield from csv.DictReader(stream)
        return
    for path in sorted(root.glob("*/summary.csv")):
        with path.open(encoding="utf-8", newline="") as stream:
            for row in csv.DictReader(stream):
                if row["status"] != "scored":
                    raise ValueError(f"Check unavailable targeted trials before comparing: {path}")
                row["job"] = path.parent.name
                row["directory"] = str(Path(row["job"]) / row["directory"])
                yield row


def attempts(root, log_only):
    """Index physical attempts and verify the policy actually used by each layout."""
    indexed = {}
    for row in attempt_rows(root):
        if row["route"] != "preset":
            continue
        key = row["strategy"], row["case_id"]
        if key in indexed:
            raise ValueError(f"Duplicate preset attempt: {key}")
        indexed[key] = row
        if row["status"] == "scored":
            job = root / row["job"]
            path = job / row["layout"] / "tracking.yaml"
            recovery = yaml.safe_load(path.read_text(encoding="utf-8"))["foundationpose"]["recovery"]
            if not recovery["enabled"] or recovery.get("log_only", False) != log_only:
                raise ValueError(f"Unexpected SAM 2.1 policy in {path}")
            # Only explicit benchmark symmetries affect the evaluator. Automatic
            # axial locking changes the controller's pose but not the scoring rule.
            protocol = job / "protocol.json"
            if protocol.is_file():
                layouts = json.loads(protocol.read_text(encoding="utf-8"))["protocol"]["layouts"]
                row["scoring_symmetry"] = layouts[row["layout"]][row["target"]].get("symmetry")
    return indexed


def frame_errors(directory, target, symmetry=None):
    """Score usable poses at capture time while retaining withheld frames in the log.

    Relative drift starts from the true seed. Absolute error includes the
    registration error. TCP drift measures only the tracking correction and
    uses the grasp active when the image was captured.
    """
    task = json.loads((directory / "evaluation.json").read_text(encoding="utf-8"))["task"]
    tracking = task.get("tracking", {})
    if not tracking.get("samples"):
        return
    if tracking["seed_stamp_ns"] != task["capture_ns"]:
        raise ValueError("This comparison requires the original registration seed.")
    with np.load(directory / "reference.npz", allow_pickle=False) as reference:
        trace = reference[target]
    initial = reference_pose(trace, task["capture_ns"])
    registered = np.asarray(task["preset"]["planning_from_object"])
    raw_seed = np.asarray(task["preset"].get("raw_planning_from_object", registered))
    inverse_raw_seed = np.linalg.inv(raw_seed)
    for sample in tracking["samples"]:
        row = {name: sample.get(name) for name in (
            "stamp_ns", "phase", "state", "mask_check", "mask_iou", "mask_pixels", "valid_mask_pixels",
            "registration_attempted", "registration_iou", "stale", "age_s", "inference_s",
        )}
        stamp = sample["stamp_ns"]
        actual = reference_pose(trace, stamp)
        if "motion_from_seed" in sample and initial is not None and actual is not None:
            motion = np.asarray(sample["motion_from_seed"])
            row["drift_mm"], row["drift_deg"] = pose_error(motion @ initial, actual, symmetry)
            row["pose_mm"], row["pose_deg"] = pose_error(motion @ registered, actual, symmetry)
            # Keep true tracker spin visible even when control ignores motion around the CAD axis.
            if "raw_planning_from_object" in sample or not task["preset"].get("symmetry"):
                raw = np.asarray(sample.get("raw_planning_from_object", motion @ registered))
                row["raw_drift_mm"], row["raw_drift_deg"] = pose_error(raw @ inverse_raw_seed @ initial, actual)
                row["raw_pose_mm"], row["raw_pose_deg"] = pose_error(raw, actual)
            # Each reselection records the old seed TCP at the rejected frame.
            tcp = next((event["seed_tcp"] for event in task.get("reselections", [])
                        if stamp <= event["stamp_ns"]), tracking["seed_tcp"])
            row["tcp_mm"], row["tcp_deg"] = pose_error(motion @ tcp, actual @ np.linalg.inv(initial) @ tcp)
        yield row


def summarize(row, frames):
    """Report coverage separately from error so withheld poses never score as zero."""
    summary = {key: row.get(key) for key in (
        "status", "lifted", "success", "outcome", "error", "registration_mm", "registration_deg",
    )}
    valid = [frame for frame in frames if "drift_mm" in frame]
    # Older runs only record the state returned to the controller.
    alerts = sum((f["mask_check"] or f["state"]) in ("suspect", "lost")
                 or bool(f["registration_attempted"]) for f in frames)
    summary.update(frames=len(frames), aligned=len(valid), alerts=alerts,
                   retries=sum(bool(f["registration_attempted"]) for f in frames))
    if valid:
        for key in ("drift_mm", "drift_deg", "pose_mm", "pose_deg", "tcp_mm"):
            values = [frame[key] for frame in valid]
            summary[key] = float(np.median(values))
            summary[f"p95_{key}"] = float(np.percentile(values, 95))
        for key in ("mm", "deg"):
            if not np.isclose(summary[f"drift_{key}"], float(row[f"tracking_{key}"])):
                raise ValueError(f"Tracking score differs from the suite in {row['directory']}")
    return summary


def main():
    """Write matched case and timestamp tables to the diagnostic run directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, required=True, help="Enforced suite or parent of targeted runs.")
    parser.add_argument("--log-only", type=Path, required=True, help="Diagnostic suite or parent of targeted runs.")
    args = parser.parse_args()
    roots = {"baseline": args.baseline, "log_only": args.log_only}
    runs = {name: attempts(root, name == "log_only") for name, root in roots.items()}
    if not runs["baseline"] or runs["baseline"].keys() != runs["log_only"].keys():
        parser.error("Both suites must contain the same nonempty preset case and strategy pairs.")
    pairs, frames = [], []
    for key, first in runs["baseline"].items():
        other = runs["log_only"][key]
        if (first["status"] == other["status"] == "scored" and
                any(first.get(k) != other.get(k) for k in (
                    "scene_sha256", "camera_model", "library_sha256", "cad", "tracker", "condition", "scoring_symmetry"
                ))):
            parser.error(f"Inputs differ for {key}.")
        identity = {k: first[k] for k in ("case_id", "strategy", "layout", "target")}
        pair = identity.copy()
        for name, root in roots.items():
            row = runs[name][key]
            data = (list(frame_errors(root / row["directory"], row["target"], row.get("scoring_symmetry")))
                    if row["status"] == "scored" else [])
            frames.extend(dict(identity, policy=name, **frame) for frame in data)
            pair.update({f"{name}_{k}": v for k, v in summarize(row, data).items()})
        pairs.append(pair)
    write_rows(args.log_only / "mask_comparison.csv", pairs)
    write_rows(args.log_only / "tracking_frames.csv", frames)
    print(f"Compared {len(pairs)} pairs and {len(frames)} tracking samples.")


if __name__ == "__main__":
    main()
