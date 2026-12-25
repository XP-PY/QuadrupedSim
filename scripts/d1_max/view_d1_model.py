#!/usr/bin/env python3
"""View the nominal D1 Max pose or simulate a passive drop in a desktop window."""

import argparse
import os
from pathlib import Path
import time

import mujoco
import mujoco.viewer


def main():
    """Launch the viewer in pose inspection or passive simulation mode."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("pose", "standing", "passive"), default="pose")
    parser.add_argument("--collisions", action="store_true", help="Show the robot's collision geometry.")
    args = parser.parse_args()
    if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
        parser.error("No graphical session is available. Run python scripts/d1_max/check_d1_model.py for offscreen checks.")
    scene_path = Path(__file__).resolve().parents[2] / "sim/robots/d1_max/scene.xml"
    if not scene_path.is_file():
        parser.error("Run python scripts/d1_max/build_d1_model.py to generate the robot description and scene.")
    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    key_name = {"pose": "home", "standing": "standing", "passive": "drop"}[args.mode]
    mujoco.mj_resetDataKeyframe(model, data, model.key(key_name).id)
    mujoco.mj_forward(model, data)
    frame_period = 0.02
    physics_steps = max(1, round(frame_period / model.opt.timestep))
    print("Pose mode updates kinematics only. Passive mode steps the simulation with zero commanded torque.")
    with mujoco.viewer.launch_passive(model, data) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = [0, 0, 0.3]
            viewer.cam.distance = 1.9
            viewer.cam.azimuth = 135
            viewer.cam.elevation = -22
            viewer.opt.geomgroup[1] = not args.collisions
            viewer.opt.geomgroup[3] = args.collisions
        while viewer.is_running():
            start = time.monotonic()
            with viewer.lock():
                if args.mode == "passive":
                    mujoco.mj_step(model, data, nstep=physics_steps)
                else:
                    mujoco.mj_forward(model, data)
            viewer.sync()
            time.sleep(max(0.0, frame_period - (time.monotonic() - start)))


if __name__ == "__main__":
    main()
