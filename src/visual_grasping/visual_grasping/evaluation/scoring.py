"""Physical outcome metrics independent of ROS and planner reports."""

from collections import Counter

import numpy as np


def score_paths(paths, expected, placement, completed):
    """Score the requested object's trajectory and all unintended displacements.

    Args:
        paths: Body names mapped to synchronized rows of time and XYZ in meters.
        expected: Name of the body the evaluator expects to be placed.
        placement: Desired XY location in world meters.
        completed: Whether the task process finished the motion sequence.

    Returns:
        Placement metrics, wrong lifts, disturbed objects and overall success.
    """
    samples = paths[expected]
    lift = float(samples[:, 3].max() - samples[0, 3])
    placement_error = float(np.linalg.norm(samples[-1, 1:3] - placement))
    final_height_error = float(abs(samples[-1, 3] - samples[0, 3]))
    others = {}
    for name, path in paths.items():
        if name == expected:
            continue
        displacement = path[:, 1:] - path[0, 1:]
        others[name] = {
            "lift_m": float(displacement[:, 2].max()),
            "max_displacement_m": float(np.linalg.norm(displacement, axis=1).max()),
        }
    wrong = [name for name, data in others.items() if data["lift_m"] >= 0.020]
    disturbed = [name for name, data in others.items() if data["max_displacement_m"] > 0.010]
    lifted = 0.07 <= lift <= 0.30
    placed = lifted and placement_error <= 0.04 and final_height_error <= 0.020
    success = completed and placed and not disturbed
    return {
        "lift_m": lift,
        "placement_error_m": placement_error,
        "final_height_error_m": final_height_error,
        "other_objects": others,
        "wrong_picks": wrong,
        "disturbed_objects": disturbed,
        "lifted": lifted,
        "placed": placed,
        "success": success,
    }


def aggregate(rows):
    """Separate setup errors and unreviewed assets from scored physical attempts."""
    attempts = [r for r in rows if r["status"] == "scored"]
    count = len(attempts)
    successes = sum(r["success"] for r in attempts)
    return {
        "requested": len(rows),
        "attempted": count,
        "unavailable": len(rows) - count,
        "successes": successes,
        "success_rate": successes / count if count else None,
        "lifted": sum(r["lifted"] for r in attempts),
        "placed": sum(r["placed"] for r in attempts),
        "wrong_picks": sum(bool(r["wrong_picks"]) for r in attempts),
        "disturbances": sum(bool(r["disturbances"]) for r in attempts),
        "outcomes": dict(Counter(r["outcome"] for r in rows)),
    }
