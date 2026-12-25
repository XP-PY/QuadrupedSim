"""Drive the D1 Max on flat ground with GLFW, Sim2Motor and MuJoCo."""

import argparse
import os
import sys
from collections import deque
from math import atan2, degrees
from pathlib import Path
from time import monotonic, sleep

# Select the desktop backend before importing MuJoCo.
os.environ["MUJOCO_GL"] = "glfw"

import glfw
import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from rl_locomotion.simulation.actuators import BODY_PROFILES
from rl_locomotion.simulation.manual_drive import ManualDrive
from rl_locomotion.simulation.scene import visual_model

MINT = (0.31, 0.92, 0.77)
WHITE = (0.94, 0.97, 1.0)
MUTED = (0.71, 0.79, 0.88)
GOLD = (1.0, 0.77, 0.38)


class Viewer:
    """Handle desktop controls, a follow camera and live drive telemetry."""

    def __init__(self, drive: ManualDrive) -> None:
        """Create display-only geometry buffers for the current simulation."""
        self.drive = drive
        self.paused = self.overview = False
        self.distance = 2.5
        self.azimuth, self.elevation = 32.0, -23.0
        self.camera = mj.MjvCamera()
        self.options = mj.MjvOption()
        self.options.geomgroup[3:] = 0
        self.options.sitegroup[:] = 0
        self.trail = deque(maxlen=150)
        self.scene = mj.MjvScene(drive.model, maxgeom=drive.model.ngeom + self.trail.maxlen + 8)
        self.cursor = None

    def on_key(self, window, key, _scancode, action, _mods) -> None:
        """Apply each view or simulation command once per key press."""
        if action != glfw.PRESS:
            return
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif key == glfw.KEY_SPACE:
            self.paused = not self.paused
        elif key == glfw.KEY_R:
            self.drive.reset()
            self.trail.clear()
        elif key == glfw.KEY_V:
            self.overview = not self.overview
        elif key == glfw.KEY_F:
            self.drive.toggle_loss()
        elif key == glfw.KEY_C:
            self.drive.toggle_calibration()

    def scroll(self, _window, _dx, dy) -> None:
        """Zoom the active view without changing the physics model."""
        self.distance = float(np.clip(self.distance * 0.88**dy, 1.55, 6.0))

    def inputs(self, window) -> tuple[int, int]:
        """Poll held drive keys while focused and orbit with the left mouse button."""
        x, y = glfw.get_cursor_pos(window)
        if self.cursor and glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS:
            self.azimuth += (x - self.cursor[0]) * 0.3
            self.elevation = float(np.clip(self.elevation + (y - self.cursor[1]) * 0.25, -85, -5))
        self.cursor = x, y
        if not glfw.get_window_attrib(window, glfw.FOCUSED):
            return 0, 0

        def held(letter, arrow):
            """Accept either of the keys bound to one direction."""
            return int(any(glfw.get_key(window, k) == glfw.PRESS for k in (letter, arrow)))

        forward = held(glfw.KEY_W, glfw.KEY_UP) - held(glfw.KEY_S, glfw.KEY_DOWN)
        turn = held(glfw.KEY_A, glfw.KEY_LEFT) - held(glfw.KEY_D, glfw.KEY_RIGHT)
        return forward, turn

    def draw(self, window, context) -> None:
        """Render the robot and a short, non-colliding ground trace."""
        width, height = glfw.get_framebuffer_size(window)
        if min(width, height) < 2:
            return
        drive, camera = self.drive, self.camera
        model, data, base = drive.model, drive.data, drive.base
        yaw = degrees(atan2(base.xmat[3], base.xmat[0]))
        camera.lookat[:] = base.xpos
        camera.lookat[2] = 0.32
        camera.azimuth = 90.0 if self.overview else yaw + self.azimuth
        camera.elevation = -89.9 if self.overview else self.elevation
        camera.distance = self.distance * (3 if self.overview else 1)
        model.light_pos[0] = base.xpos + [0.5, -0.5, 1.8]
        model.stat.center[:2] = base.xpos[:2]
        mj.mj_camlight(model, data)
        mj.mjv_updateScene(
            model, data, self.options, None, camera, mj.mjtCatBit.mjCAT_ALL, self.scene
        )
        self.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = not self.overview

        point = np.array([*base.xpos[:2], 0.005])
        if not self.trail or np.linalg.norm(point - self.trail[-1]) > 0.09:
            self.trail.append(point)
        for p in self.trail:
            self.marker(p, p + [0, 0, 0.001], mj.mjtGeom.mjGEOM_CAPSULE, 0.014)
        ahead = np.array([base.xmat[0], base.xmat[3], 0.0])
        start = point + 0.56 * ahead
        self.marker(start, start + 0.25 * ahead, mj.mjtGeom.mjGEOM_ARROW, 0.025)

        mj.mjr_render(mj.MjrRect(0, 0, width, height), self.scene, context)
        self.overlay(context, width, height, yaw)
        glfw.swap_buffers(window)

    def marker(self, start, end, kind, size) -> None:
        """Add a direction arrow or trail marker to the visual scene only."""
        geom = self.scene.geoms[self.scene.ngeom]
        self.scene.ngeom += 1
        mj.mjv_initGeom(
            geom,
            kind,
            np.zeros(3),
            np.zeros(3),
            np.eye(3).ravel(),
            np.array([*MINT, 1.0], dtype=np.float32),
        )
        mj.mjv_connector(geom, kind, size, start, end)

    def overlay(self, context, width, height, yaw) -> None:
        """Show measured body motion and target versus actual wheel speeds."""
        drive = self.drive
        velocity = drive.data.qvel
        speed = velocity[:3] @ drive.base.xmat.reshape(3, 3)[:, 0]
        state = "PAUSED" if self.paused else "DRIVE" if drive.targets.any() else "HOLD"
        profile = drive.motors.profile.title()
        if drive.calibrated:
            profile = "Calibrated"
        elif drive.extra_loss:
            profile = "+0.36 Nm"

        def panel(x, y, w, h):
            """Draw a dark panel and return a writer for its OpenGL viewport."""
            mj.mjr_rectangle(mj.MjrRect(x, height - y - h, w, h), 0.043, 0.083, 0.125, 0.88)

            def label(left, top, value, color=WHITE):
                """Position text relative to the most recently drawn rectangle."""
                mj.mjr_text(mj.mjtFont.mjFONT_NORMAL, value, context, left / w, 1 - top / h, *color)

            return label

        label = panel(16, 16, 296, 150)
        label(16, 28, "D1 MAX   /   SIM2MOTOR", MINT)
        label(16, 57, f"{state}      {drive.data.time:.1f} s", GOLD if self.paused else WHITE)
        label(16, 83, f"Speed   {speed:+.2f} m/s")
        label(16, 109, f"Turn      {velocity[5]:+.2f} rad/s")
        label(
            16, 135, f"Profile    {profile}", GOLD if profile != "Original" else MUTED
        )
        label = panel(width - 300, 16, 284, 150)
        label(16, 28, "rad/s", MUTED)
        label(86, 28, "Target", GOLD)
        label(191, 28, "Actual", MINT)
        for i, axis in enumerate(drive.motors.wheels):
            y = 57 + i * 26
            name = drive.motors.hardware_names[axis][:2].upper().replace("B", "R")
            label(16, y, name)
            label(86, y, f"{drive.targets[i]:+.2f}", GOLD)
            label(191, y, f"{velocity[drive.wheel_v[i]]:+.2f}", MINT)

        x, y = drive.base.xpos[:2]
        label = panel(0, height - 66, width, 66)
        view = "Top" if self.overview else "Follow"
        label(
            20,
            26,
            f"{view}     X {x:.2f} m     Y {y:.2f} m     Heading {yaw:.0f} deg",
            MINT,
        )
        hints = "WASD Drive   Space Pause   R Reset   C Fit   F Loss   V View   Esc Exit"
        if width >= 1150:
            hints = (
                "W/S Drive    A/D Turn    Space Pause    R Reset    C Calibration    F Loss"
                "    V View    Drag / Scroll Camera    Esc Exit"
            )
        label(20, 53, hints, MUTED)


def main() -> None:
    """Start a desktop simulation and release all OpenGL resources on exit."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=BODY_PROFILES, default="original",
                        help="Initial whole-body actuator and ground profile.")
    args = parser.parse_args()
    if not glfw.init():
        raise SystemExit(
            "GLFW needs a graphical desktop. Start the viewer from a desktop terminal."
        )
    window = context = None
    try:
        print("Loading the D1 Max visual meshes and Sim2Motor drives...", flush=True)
        model = visual_model()
        viewer = Viewer(ManualDrive(model, profile=args.profile))
        screen = glfw.get_video_mode(glfw.get_primary_monitor()).size
        window = glfw.create_window(
            min(1200, screen.width - 60),
            min(780, screen.height - 100),
            "D1 Max | Manual drive",
            None,
            None,
        )
        if not window:
            raise RuntimeError("Cannot create the MuJoCo window.")
        glfw.set_window_size_limits(window, 740, 500, glfw.DONT_CARE, glfw.DONT_CARE)
        glfw.make_context_current(window)
        glfw.swap_interval(0)
        glfw.set_key_callback(window, viewer.on_key)
        glfw.set_scroll_callback(window, viewer.scroll)
        context = mj.MjrContext(model, mj.mjtFontScale.mjFONTSCALE_150)
        print("Ready. Focus the window to drive with WASD or arrows. Esc closes it.", flush=True)
        previous = monotonic()
        budget = 0.0
        while not glfw.window_should_close(window):
            start = monotonic()
            glfw.poll_events()
            forward, turn = viewer.inputs(window)
            # Bound catch-up after a window drag or a slow frame. Keep the physics step fixed.
            budget = 0.0 if viewer.paused else budget + min(start - previous, 0.1)
            previous = start
            while budget >= model.opt.timestep:
                viewer.drive.step(forward, turn)
                budget -= model.opt.timestep
            viewer.draw(window, context)
            sleep(max(0, 1 / 30 - (monotonic() - start)))
    finally:
        if context is not None:
            context.free()
        if window:
            glfw.destroy_window(window)
        glfw.terminate()


if __name__ == "__main__":
    main()
