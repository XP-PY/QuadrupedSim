"""Exercise the cuRobo boundary without requiring a GPU in the ROS process."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from visual_grasping.configuration import approach_reaches_grasp, select_strategy
from visual_grasping.planning_execution.control_strategies.curobo import (
    Retargeter, scene_boxes, target_box, validate_path,
)
from visual_grasping.planning_execution.control_strategies.mpc import (
    PathMPC, Reference, ReplanRequired,
)
from visual_grasping.planning_execution.control_strategies.mpc_control import RollingControl


def options(**settings):
    """Resolve only the new strategy, preserving the original MPC configuration."""
    config = dict(target_tracker="foundationpose", curobo_mpc=settings)
    select_strategy(config, "curobo_mpc")
    assert approach_reaches_grasp(config) and "mpc" not in config
    return config["curobo_mpc"]


@pytest.mark.parametrize("bad", [{"update_translation_m": 0.}, {"update_rotation_deg": np.nan},
                                {"horizon": 1}, {"step_s": 2.}])
def test_invalid_options(bad):
    """Reject invalid update gates and inherited controller settings."""
    with pytest.raises(ValueError):
        options(**bad)


def test_update_thresholds():
    """Use the last accepted pose for comparison and tighten at the endpoint."""
    loop = RollingControl.__new__(RollingControl)
    loop.options = dict(options(), position_tolerance_m=.003, rotation_tolerance_deg=4.)
    loop.progress, loop.reference = 0., SimpleNamespace(duration=1.)
    loop.corrected_goal = None
    assert loop.needs_correction()
    loop.goal, loop.corrected_goal = np.eye(4), np.eye(4)
    loop.goal[1, 3] = .004
    assert not loop.needs_correction()
    loop.goal[1, 3] = .006
    assert loop.needs_correction()
    loop.goal[1, 3] = 0.
    loop.goal[:3, :3] = Rotation.from_euler("x", 4., degrees=True).as_matrix()
    assert loop.needs_correction()
    loop.goal[:3, :3] = Rotation.from_euler("x", 2.5, degrees=True).as_matrix()
    assert not loop.needs_correction()
    loop.progress = 1.
    assert loop.needs_correction()


def test_target_and_scene():
    """Keep the rotated CAD center and refuse to silently omit other geometry."""
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_euler("z", 90., degrees=True).as_matrix()
    transform[:3, 3] = [.1, .2, .3]
    mesh = SimpleNamespace(vertices=np.array([[0., -.03, -.04], [.04, .03, .04]]),
                           supported_pose=lambda: transform)
    pick = SimpleNamespace(mesh=mesh)
    frame, size = target_box(pick)
    np.testing.assert_allclose(frame[:3, 3], [.1, .22, .3])
    np.testing.assert_allclose(size, [.04, .06, .08])
    table = SimpleNamespace(id="table", header=SimpleNamespace(frame_id="map"), meshes=[object()])
    scene = SimpleNamespace(world=SimpleNamespace(collision_objects=[table]))
    with pytest.raises(ValueError, match="Unsupported"):
        scene_boxes(scene, "map", pick)
    table.meshes, table.planes = [], []
    table.primitives = [SimpleNamespace(BOX=1, type=1, dimensions=[1., .9, .2])]
    table.pose = SimpleNamespace(position=SimpleNamespace(x=.2, y=0., z=0.),
                                 orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))
    table.primitive_poses = [table.pose]
    boxes = scene_boxes(scene, "map", pick)
    np.testing.assert_allclose(boxes["table_0"]["pose"], [.4, 0., 0., 1., 0., 0., 0.])
    np.testing.assert_allclose(boxes["target"]["pose"][3:], [2**-.5, 0., 0., 2**-.5])


def test_remaining_seed():
    """Use measured positions and velocities, sampling only the remaining path."""
    pytest.importorskip("casadi")
    corrector = Retargeter.__new__(Retargeter)
    corrector.request = Mock()
    corrector.horizon = 16
    ref = Reference.from_samples(np.stack([np.full(6, i) for i in range(3)]), .1)
    corrector.solve(ref, .1, np.full(6, .95), np.full(6, .3), np.eye(4), np.eye(4))
    payload = corrector.request.call_args.args[0]
    seed = np.array(payload["seed"])
    assert seed.shape == (16, 6)
    np.testing.assert_allclose(seed[0], .95)
    np.testing.assert_allclose(seed[1:, 0], np.linspace(1., 2., 16)[1:])
    np.testing.assert_allclose(payload["v"], .3)


def test_rejected_paths():
    """Reject solver failures, displaced starts, bad endpoints and collisions."""
    model = Mock()
    model.forward.return_value = np.eye(4)[None]
    model.valid_horizon.return_value = False
    args = (model, np.zeros(6), 0., np.eye(4), np.eye(4), np.eye(4))
    q = np.zeros((3, 6))
    q[-1, 0] = .04
    with pytest.raises(ReplanRequired, match="trajectory failed"):
        validate_path({"failure": "trajectory"}, *args)
    with pytest.raises(ReplanRequired, match="start"):
        validate_path(dict(q=q + .1, dt=.04), *args)
    with pytest.raises(ReplanRequired, match="MoveIt"):
        validate_path(dict(q=q, dt=.04), *args)
    samples = model.valid_horizon.call_args.args[0]
    np.testing.assert_allclose(samples[-1], q[-1])
    assert np.max(np.abs(np.diff(samples, axis=0))) <= .010001
    model.forward.return_value[0, 1, 3] = .002
    with pytest.raises(ReplanRequired, match="endpoint"):
        validate_path(dict(q=q, dt=.04), *args)


def test_joint_tracking_at_endpoint():
    """Track the corrected endpoint even when the old Cartesian goal disagrees."""
    pytest.importorskip("casadi")
    pytest.importorskip("csnlp")
    model = Mock()
    model.forward.return_value = np.eye(4)[None]
    model.valid_horizon.return_value = True
    q = np.zeros((3, 6))
    q[-1, 0] = .04
    ref, _ = validate_path(dict(q=q, dt=.04), model, q[0], 0., np.eye(4), np.eye(4), np.eye(4))
    assert ref.duration == pytest.approx(.08)
    mpc = PathMPC(options(), np.tile([-.5, .5], (6, 1)), np.full(6, .6), np.full(6, 1.6), ref, None)
    goal = np.eye(4)
    goal[0, 3] = -.04
    _, targets, _, _ = mpc.solve(q[0], ref.duration, goal, q[0])
    assert targets[0, 0] > 0
