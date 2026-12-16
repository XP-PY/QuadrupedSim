#!/usr/bin/env python3
"""Run the stationary D1 Max tabletop pick-and-place demonstration."""

import argparse
from contextlib import nullcontext
import os
from pathlib import Path
import time

import mujoco
import mujoco.viewer
import numpy as np


SCENE = Path(__file__).resolve().parents[2] / "sim/scenes/visual_grasping/d1_max_nova5_tabletop/scene.xml"


def run_grasp(model, data, viewer):
    """Move through the configured poses and verify the physical grasp.

    Args:
        model: Generated tabletop scene with arm, jaws, and movable target.
        data: Simulation state initialized to the observation keyframe.
        viewer: Optional passive viewer to synchronize during motion.

    Returns:
        Lift height and horizontal placement error in meters.

    Raises:
        RuntimeError: If unexpected contact occurs or the pick and place fails.
        InterruptedError: If the viewer closes during the demonstration.
    """
    gripper = model.actuator("gripper_close").id
    open_target, close_target = model.actuator_ctrlrange[gripper]
    cube = model.geom("target_cube").id
    table = model.geom("tabletop").id
    fingertips = {model.geom(name).id for name in ("left_pad", "right_pad")}
    allowed_cube_contacts = fingertips | {table}
    timestep = model.opt.timestep
    frame_steps = max(1, round(0.02 / timestep))

    def advance(pose, closing, duration, settle):
        """Interpolate position targets and hold them while checking contacts."""
        start = data.ctrl.copy()
        target = model.key(pose).ctrl.copy()
        target[gripper] = close_target if closing else open_target
        moving_steps = max(1, round(duration / timestep))
        total = moving_steps + round(settle / timestep)
        for first in range(1, total + 1, frame_steps):
            frame_start = time.monotonic()
            stop = min(first + frame_steps, total + 1)
            with viewer.lock() if viewer is not None else nullcontext():
                for step in range(first, stop):
                    progress = min(1.0, step / moving_steps)
                    blend = progress * progress * (3 - 2 * progress)
                    data.ctrl[:] = start + blend * (target - start)
                    mujoco.mj_step(model, data)
                    for contact in data.contact:
                        a, b = contact.geom1, contact.geom2
                        if cube in (a, b) and (b if a == cube else a) in allowed_cube_contacts:
                            continue
                        raise RuntimeError(
                            f"Unexpected contact at {pose}: {model.geom(a).name}, {model.geom(b).name}."
                        )
            if viewer is not None:
                if not viewer.is_running():
                    raise InterruptedError("The viewer was closed.")
                viewer.sync(state_only=True)
                elapsed = time.monotonic() - frame_start
                time.sleep(max(0.0, (stop - first) * timestep - elapsed))

    advance("observe", False, 0.1, 0.5)
    start_z = float(data.body("target").xpos[2])
    base_position = data.body("BASE_LINK").xpos.copy()
    advance("at_target", False, 1.3, 0.52)
    advance("at_target", True, 0.25, 0.6)
    touching = set()
    for contact in data.contact:
        pair = {contact.geom1, contact.geom2}
        if cube in pair:
            touching.update(pair - {cube})
    if not fingertips <= touching:
        raise RuntimeError("The two fingers did not both contact the target.")

    advance("lifted", True, 1.3, 1.5)
    lift_height = float(data.body("target").xpos[2]) - start_z
    if lift_height < 0.10:
        raise RuntimeError(f"The target only lifted {lift_height:.3f} m.")
    advance("above_placement", True, 1.3, 0.52)
    advance("at_placement", True, 1.3, 0.52)
    advance("at_placement", False, 0.25, 0.6)
    advance("above_placement", False, 1.3, 0.52)

    target_xy = data.body("target").xpos[:2]
    placement = data.geom("placement_marker").xpos[:2]
    error = float(np.linalg.norm(target_xy - placement))
    if error > 0.025 or abs(float(data.body("target").xpos[2]) - start_z) > 0.01:
        raise RuntimeError(f"The target did not settle in the placement area. XY error: {error:.3f} m.")
    if not np.array_equal(data.body("BASE_LINK").xpos, base_position):
        raise RuntimeError("The D1 Max base moved during the grasp.")
    return lift_height, error


def main():
    """Run the grasp headlessly or animate it in the chosen viewer perspective."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--view", choices=("overview", "wrist"), help="Open a MuJoCo viewer.")
    options = parser.parse_args()
    if options.view and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        parser.error("A desktop session is required for --view.")
    if not SCENE.is_file():
        parser.error("Build the scene with python -m scripts.d1_max_nova5_tabletop.build_scene.")
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("observe").id)
    mujoco.mj_forward(model, data)

    session = mujoco.viewer.launch_passive(model, data) if options.view else nullcontext()
    try:
        with session as viewer:
            if viewer is not None:
                with viewer.lock():
                    mujoco.mjv_defaultFreeCamera(model, viewer.cam)
                    if options.view == "wrist":
                        viewer.cam.fixedcamid = model.camera("wrist_camera").id
                        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
            print("Running the tabletop pick and place.", flush=True)
            lift, error = run_grasp(model, data, viewer)
            print(f"Pick and place succeeded. Lift: {lift:.3f} m. Placement error: {error:.3f} m.")
            while viewer is not None and viewer.is_running():
                viewer.sync(state_only=True)
                time.sleep(0.02)
    except InterruptedError:
        return
    except RuntimeError as error:
        parser.exit(1, f"Grasp demo failed. {error}\n")


if __name__ == "__main__":
    main()
