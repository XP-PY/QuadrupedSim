"""Convert base-relative flange rotations to Dobot V4 fixed-axis angles."""

import math

import numpy as np


def rpy(rotation):
    """Return fixed-axis XYZ angles in degrees for a base-relative rotation."""
    x, y, z = rotation
    return np.degrees([math.atan2(z[1], z[2]), math.atan2(-z[0], math.hypot(z[1], z[2])),
                       math.atan2(y[0], x[0])])


def continuous_rpy(rotation, reference):
    """Choose the fixed-axis XYZ representation nearest the last wire angles.

    Args:
        rotation: Target 3x3 rotation matrix.
        reference: Previous ServoP angles or initial measured angles in degrees.

    Returns:
        Equivalent unwrapped angles in degrees, including at pitch ±90 degrees.
    """
    origin = np.asarray(reference)
    roll, pitch, yaw = rpy(rotation)
    if math.hypot(rotation[2, 1], rotation[2, 2]) < 1e-10:
        # Only roll - sign(pitch)*yaw is observable. Split its change evenly.
        sign = math.copysign(1., pitch)
        angle = math.degrees(math.atan2(-rotation[1, 2], rotation[1, 1]))
        delta = math.remainder(angle - (origin[0] - sign * origin[2]), 360.) / 2
        return origin + (delta, math.remainder(pitch - origin[1], 360.), -sign * delta)
    branches = np.array(((roll, pitch, yaw), (roll + 180., 180. - pitch, yaw + 180.)))
    offsets = (branches - origin + 180.) % 360. - 180.
    return origin + offsets[np.argmin(np.sum(offsets**2, axis=1))]
