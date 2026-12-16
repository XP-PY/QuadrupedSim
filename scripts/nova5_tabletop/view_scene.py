#!/usr/bin/env python3
"""View the tabletop scene from an overview or the wrist camera."""

import argparse
import os
from pathlib import Path
import time

import mujoco
import mujoco.viewer


SCENE = Path(__file__).resolve().parents[2] / "sim/scenes/visual_grasping/nova5_tabletop/scene.xml"


def main():
    """Start at the observation pose and step the model while the viewer is open."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wrist", action="store_true", help="Start in the wrist camera view.")
    parser.add_argument("--scene", type=Path, default=SCENE, help="Path to a tabletop MJCF scene.")
    options = parser.parse_args()
    if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
        parser.error("A desktop session is required to open the MuJoCo viewer.")
    if not options.scene.is_file():
        parser.error(f"Scene not found: {options.scene}. Run its build script first.")
    model = mujoco.MjModel.from_xml_path(str(options.scene))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("observe").id)
    mujoco.mj_forward(model, data)
    steps = max(1, round(0.02 / model.opt.timestep))
    hinge = model.joint("left_finger_joint").type[0] == mujoco.mjtJoint.mjJNT_HINGE
    unit = "closing angle in radians" if hinge else "finger travel in meters"
    print(f"Use gripper_close in the Control panel. The value is the {unit}.")
    with mujoco.viewer.launch_passive(model, data) as viewer:
        with viewer.lock():
            if options.scene.resolve() == SCENE:
                viewer.cam.lookat[:] = [0.25, 0, 0.11]
                viewer.cam.distance = 1.65
                viewer.cam.azimuth = -140
                viewer.cam.elevation = -21
            else:
                mujoco.mjv_defaultFreeCamera(model, viewer.cam)
            viewer.opt.geomgroup[3] = 0
            if options.wrist:
                viewer.cam.fixedcamid = model.camera("wrist_camera").id
                viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
        while viewer.is_running():
            start = time.monotonic()
            with viewer.lock():
                mujoco.mj_step(model, data, nstep=steps)
            viewer.sync()
            time.sleep(max(0.0, steps * model.opt.timestep - (time.monotonic() - start)))


if __name__ == "__main__":
    main()
