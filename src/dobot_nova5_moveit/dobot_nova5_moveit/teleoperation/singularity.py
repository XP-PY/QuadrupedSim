"""Compute the MoveIt start threshold and read-only flange metrics."""

import math


def condition_limits(servo):
    """Return Humble Servo's slowdown, approach stop and all-direction stop limits."""
    low = servo["lower_singularity_threshold"]
    high = servo["hard_stop_singularity_threshold"]
    multiplier = servo["leaving_singularity_threshold_multiplier"]
    # MoveIt 2.5 applies the multiplier to the interval, not to the upper value.
    retreat = low + (high - low) * multiplier
    if not (0 < low < high <= retreat and math.isfinite(retreat)):
        raise ValueError("Invalid Servo singularity thresholds.")
    return low, high, retreat


def flange_condition(model, data):
    """Return the Link6 Jacobian condition number after measured forward kinematics.

    Only the ServoJ route uses this value to inhibit a new start.
    The ordering is linear then angular velocity, in metres and radians.
    """
    import mujoco as mj
    import numpy as np

    jacobian = np.empty((6, model.nv))
    mj.mj_jacBody(model, data, jacobian[:3], jacobian[3:], model.body("Link6").id)
    try:
        condition = np.linalg.cond(jacobian)
    except np.linalg.LinAlgError:
        return math.inf
    return float(condition) if math.isfinite(condition) else math.inf


def shoulder_distance_mm(data):
    """Measure the wrist centre's unsigned distance from the J1/J2 plane.

    In the bare Nova 5 model, the J5 anchor lies at the J5/J6 intersection.
    The J1 and J2 axes intersect at the J1 anchor. The distance is for display.
    """
    import numpy as np

    normal = np.cross(data.xaxis[0], data.xaxis[1])
    return 1000 * abs((data.xanchor[4] - data.xanchor[0]) @ normal) / np.linalg.norm(normal)
