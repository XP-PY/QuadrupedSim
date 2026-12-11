#!/usr/bin/env python3
"""View the mounted Nova 5 and D1 Max in the MuJoCo desktop viewer."""

import argparse
import os
from pathlib import Path
import time

import mujoco
import mujoco.viewer


SCENE_PATH = Path(__file__).resolve().parents[2] / "sim/scenes/d1_max_nova5/scene.xml"


def main():
    """Show the home pose or advance free dynamics from the drop pose."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--passive", action="store_true", help="Start from the drop pose and advance free dynamics.")
    args = parser.parse_args()
    if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
        parser.error("No graphical session is available. Use scripts/d1_max_nova5/check_scene.py for offscreen validation.")
    if not SCENE_PATH.is_file():
        parser.error("Run python scripts/d1_max_nova5/build_scene.py first.")
    model = mujoco.MjModel.from_xml_path(str(SCENE_PATH))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("drop" if args.passive else "home").id)
    mujoco.mj_forward(model, data)
    frame_period = 0.02
    steps = max(1, round(frame_period / model.opt.timestep))
    with mujoco.viewer.launch_passive(model, data) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = [0, 0, 0.85]
            viewer.cam.distance = 2.9
            viewer.cam.azimuth = 135
            viewer.cam.elevation = -19
        while viewer.is_running():
            started = time.monotonic()
            if args.passive:
                with viewer.lock():
                    mujoco.mj_step(model, data, nstep=steps)
            viewer.sync()
            time.sleep(max(0.0, frame_period - (time.monotonic() - started)))


if __name__ == "__main__":
    main()
