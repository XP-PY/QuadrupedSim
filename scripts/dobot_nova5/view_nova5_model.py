#!/usr/bin/env python3
"""Run the fixed-base Nova 5 in the interactive MuJoCo viewer."""

import argparse
import os
from pathlib import Path
import time

import mujoco
import mujoco.viewer


ROBOT_DIR = Path(__file__).resolve().parents[2] / "sim/robots/dobot_nova5"


def main():
    """Open the scene at a reference keyframe with interactive position controls."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pose", default="home", help="Name of the initial keyframe.")
    parser.add_argument("--collisions", action="store_true", help="Show the arm's collision geometry.")
    args = parser.parse_args()
    if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
        parser.error("No graphical session is available. Run python scripts/dobot_nova5/check_nova5_model.py for offscreen checks.")
    scene = ROBOT_DIR / "scene.xml"
    if not scene.is_file():
        parser.error("Run python scripts/dobot_nova5/build_nova5_model.py to generate the scene.")
    model = mujoco.MjModel.from_xml_path(str(scene))
    keyframe = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, args.pose)
    if keyframe < 0:
        parser.error(f"No Nova 5 keyframe named {args.pose!r} exists in the scene.")
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, keyframe)
    mujoco.mj_forward(model, data)
    frame_period = 0.02
    steps = max(1, round(frame_period / model.opt.timestep))
    print("Set joint position targets in the viewer's Control panel. Target angles are in radians.")
    with mujoco.viewer.launch_passive(model, data) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = [0, 0, 0.55]
            viewer.cam.distance = 1.8
            viewer.cam.azimuth = 135
            viewer.cam.elevation = -18
            viewer.opt.geomgroup[1] = not args.collisions
            viewer.opt.geomgroup[3] = args.collisions
        while viewer.is_running():
            start = time.monotonic()
            with viewer.lock():
                mujoco.mj_step(model, data, nstep=steps)
            viewer.sync()
            time.sleep(max(0.0, frame_period - (time.monotonic() - start)))


if __name__ == "__main__":
    main()
