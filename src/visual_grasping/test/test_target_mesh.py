"""Check target collision frames without connecting to a running MoveIt instance."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import trimesh

from visual_grasping.interfaces import GraspCandidate
from visual_grasping.planning_execution.control_strategies.feedback import Pick
from visual_grasping.planning_execution.planner import (
    FINGERS, FLANGE, TARGET, MoveItPlanner, ros_pose, translated,
)
from visual_grasping.planning_execution.target_mesh import TargetMesh


@pytest.fixture
def cad(tmp_path):
    """Build a two-part collision model with an unrelated simulation placement."""
    folder = tmp_path / "meshes"
    folder.mkdir()
    trimesh.creation.box().export(folder / "piece.obj")
    (tmp_path / "model.xml").write_text(
        '<mujoco><asset><mesh name="part" file="meshes/piece.obj" scale=".02 .04 .06"/>'
        '</asset><worldbody><body pos="9 8 7"><geom group="2" type="sphere" size=".5"/>'
        '<geom group="3" mesh="part" pos=".02 0 0"/><geom group="3" mesh="part" pos="-.02 0 0"/>'
        '</body></worldbody></mujoco>', encoding="utf-8",
    )
    pose = translated([.3, -.1, .115])
    pose[:3, :3] = Rotation.from_euler("x", 90, degrees=True).as_matrix()
    return TargetMesh.load({"path": folder / "cad.stl"}, None, pose, .1)


def test_support_and_release_use_local_parts(cad):
    """Respect part offsets, rotation and the support without shifting the registered TCP."""
    world = cad.world_object("base")
    assert world.id == TARGET and world.header.frame_id == "base"
    assert len(world.meshes) == len(world.mesh_poses) == 2 and not world.primitives
    assert all(p == ros_pose(np.eye(4)) for p in world.mesh_poses)
    np.testing.assert_allclose(cad.vertices[:8].mean(axis=0), [.02, 0., 0.], atol=1e-8)
    np.testing.assert_allclose(cad.vertices[8:].mean(axis=0), [-.02, 0., 0.], atol=1e-8)
    assert world.pose.position.z == pytest.approx(.12025)
    lifted = cad.moved(translated([0., 0., .2]))
    assert lifted.supported_pose()[2, 3] == pytest.approx(.315)
    released = lifted.supported_pose([.05, .15])
    np.testing.assert_allclose(released[:3, 3], [.35, .05, .12025])
    assert cad.transform[2, 3] == .115


def test_move_and_attach_in_flange_frame(cad):
    """Check that validation and attachment use the same tracked CAD-to-flange pose."""
    grasp = GraspCandidate(cad.transform, "base", 1, .8, .07, "preset", .07)
    pick = Pick(grasp, np.eye(4), cad.transform[:3, 3], np.ones(3), cad)
    delta = translated([.01, .02, .03])
    delta[:3, :3] = Rotation.from_euler("z", 30, degrees=True).as_matrix()
    tracked = pick.moved(delta, 2)
    assert tracked.world_object("base").pose == ros_pose(delta @ cad.transform)
    assert tracked.candidate.stamp_ns == 2
    flange = translated([-.1, .2, .4])
    flange[:3, :3] = Rotation.from_euler("y", 45, degrees=True).as_matrix()
    planner = SimpleNamespace(apply=Mock())
    MoveItPlanner.attach(planner, flange, center_m=tracked.center_m, size_m=tracked.size_m,
                         mesh=tracked.mesh)
    held, = planner.apply.call_args.kwargs["attached"]
    assert held.link_name == held.object.header.frame_id == FLANGE
    assert held.touch_links == list(FINGERS) and not held.object.primitives
    assert held.object.meshes == cad.meshes
    assert held.object.pose == ros_pose(np.linalg.inv(flange) @ (delta @ cad.transform))


def test_unregistered_target_uses_depth_box():
    """Keep the depth-only route usable when no CAD pose has been estimated."""
    planner = SimpleNamespace(apply=Mock())
    MoveItPlanner.attach(planner, np.eye(4), center_m=np.zeros(3), size_m=np.full(3, .04))
    held, = planner.apply.call_args.kwargs["attached"]
    assert not held.object.meshes
    np.testing.assert_allclose(held.object.primitives[0].dimensions, [.04, .04, .036])


def test_registration_mesh_without_decomposition(tmp_path):
    """Use the metric CAD itself when a prepared part set is unavailable."""
    path = tmp_path / "shape.stl"
    trimesh.creation.box(extents=[20., 50., 10.]).export(path)
    shape = TargetMesh.load({"path": path, "scale_to_m": .001}, None, np.eye(4), 0.)
    assert len(shape.meshes) == 1
    np.testing.assert_allclose(np.ptp(shape.vertices, axis=0), [.02, .05, .01])
