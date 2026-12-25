"""Score the ability to retarget a preflighted grasp without moving the arm."""

import numpy as np
from scipy.spatial.transform import Rotation

from .candidate_checks import lowest_finger_z
from .control_strategies.ik_interp_mpc import EndpointIK
from .control_strategies.mpc import ReplanRequired


def probe_motions(transform, options, axial):
    """Yield independent signed base translations and rotations about the CAD origin.

    The returned transforms left-multiply both the object and the grasp. Axial
    tracking removes spin about local Z before it reaches the controller.
    """
    center = transform[:3, 3]
    for index, axis in enumerate("xyz"):
        for sign in (-1, 1):
            delta = np.eye(4)
            delta[index, 3] = sign * options["translation_m"]
            yield f"t{axis}{sign:+d}", delta
    for index, axis in enumerate("xy" if axial else "xyz"):
        for sign in (-1, 1):
            delta = np.eye(4)
            vector = transform[:3, index] * np.deg2rad(sign * options["rotation_deg"])
            delta[:3, :3] = Rotation.from_rotvec(vector).as_matrix()
            delta[:3, 3] = center - delta[:3, :3] @ center
            yield f"r{axis}{sign:+d}", delta


def endpoint_metrics(model, tcp, joints, jacobian, opening, mesh, tool, config):
    """Evaluate independent endpoint corrections under the live IK and collision limits.

    Args:
        model: MoveIt path model with an open-hand snapshot. The caller restores
            the snapshot after the virtual target motions.
        tcp: Differentiable transform from arm joints to the real tool center.
        joints: Nominal final joints in MoveIt order, in radians.
        jacobian: Six-dimensional MoveIt geometric Jacobian at the final pose.
        opening: Full-open finger joint coordinate in the planning state.
        mesh: Registered target in the current planning frame.
        tool: Gripper geometry for the complete closing stroke.
        config: Resolved single-goal IK-MPC configuration.

    Returns:
        Kinematic margins, probe outcomes and a normalized endpoint preference.
        No proposed state is dispatched or used to replace the nominal plan.
    """
    controller = config["ik_interp_mpc"]
    options = controller["endpoint_ranking"]
    bounds = np.asarray(model.position_limits())
    solver = EndpointIK(controller, bounds, joints, tcp)
    goal = np.asarray(tcp(joints))
    # Yoshikawa's volume is unchanged by a rigid reference-point shift for
    # this full six-dimensional Jacobian. The IK probes use the offset TCP.
    volume = float(np.prod(np.linalg.svd(jacobian, compute_uv=False)))
    margins = np.minimum(joints - bounds[:, 0], bounds[:, 1] - joints)
    margin = float(margins.min())
    inverse = np.linalg.inv(mesh.supported_pose())
    failures = {}
    corrections = {}
    axial = config.get("preset_symmetry") == "axial"
    probes = list(probe_motions(mesh.transform, options, axial))
    for name, delta in probes:
        target = delta @ goal
        try:
            offset = solver.endpoint_delta(target)
        except ReplanRequired as exc:
            failures[name] = str(exc)
            continue
        corrections[name] = float(np.abs(offset).max())
        if lowest_finger_z(target, tool["max_gap_m"], tool) - mesh.support_z < .002:
            failures[name] = "Finger clearance below 2 mm."
            continue
        movement = mesh.moved(delta).supported_pose() @ inverse
        if not model.valid_horizon((joints + offset)[None, :], opening, movement):
            failures[name] = "Endpoint collision or joint limit."

    total = len(probes)
    passed = total - len(failures)
    # A failed direction leaves no guaranteed reserve across the sampled set.
    reserve = 0. if failures else max(0., solver.limit - max(corrections.values()))
    preference = (.45 * passed / total + .25 * reserve / solver.limit
                  + .15 * np.clip(margin / solver.limit, 0., 1.) + .15 * volume / (volume + .05))
    if not np.isfinite(preference):
        raise RuntimeError("Non-finite endpoint score.")
    return dict(score=float(preference), manipulability=volume, joint_margin_rad=margin,
                limiting_joint=model.names()[int(margins.argmin())], reserve_rad=reserve,
                passed=passed, total=total, failures=failures, corrections_rad=corrections)
