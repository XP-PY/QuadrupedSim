"""Render benchmark references offline without sending simulator state to ROS."""

from contextlib import contextmanager
import subprocess
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from PIL import Image

from .metrics import mask_metrics, nearest_index


def comparison(rgb, depth, mask, truth, destination):
    """Save RGB, axial depth and a green/red/blue true/extra/missing mask comparison."""
    predicted = mask if mask.size else np.zeros_like(truth)
    overlay = rgb.astype(float) * 0.4
    overlay[truth & predicted] += [0, 150, 0]
    overlay[truth & ~predicted] += [0, 55, 150]
    overlay[predicted & ~truth] += [150, 0, 0]
    z = np.clip(np.nan_to_num(depth), 0, 1)
    shade = np.stack([z, 1 - np.abs(2 * z - 1), 1 - z], axis=-1) * 255
    shade[(z <= 0) | ~np.isfinite(depth)] = 0
    panels = np.concatenate((rgb, shade.astype(np.uint8), overlay.astype(np.uint8)), axis=1)
    Image.fromarray(panels).save(destination)


@contextmanager
def viewer(path, *, motion_tests=False):
    """Keep one offscreen GL context per scene and release it even on rendering errors."""
    tree = ET.parse(path)
    if motion_tests:
        from .motion import prepare_motion_scene

        prepare_motion_scene(tree.getroot(), path.parent)
        model = mj.MjModel.from_xml_string(ET.tostring(tree.getroot(), encoding="unicode"))
    else:
        model = mj.MjModel.from_xml_path(str(path))
    width, height = model.cam_resolution[model.cam("wrist_camera").id]
    model.vis.global_.offwidth = max(model.vis.global_.offwidth, width)
    model.vis.global_.offheight = max(model.vis.global_.offheight, height)
    with mj.Renderer(model, height=int(height), width=int(width)) as renderer:
        yield Reviewer(model, renderer, tree)


class Reviewer:
    """Render the observation pose and recorded failures using the original MJCF."""

    def __init__(self, model, renderer, tree):
        """Cache linked finger coefficients, free-body names and the wrist resolution."""
        self.model = model
        self.data = mj.MjData(model)
        self.renderer = renderer
        self.names = [b.get("name") for b in tree.findall("worldbody/body") if b.find("freejoint") is not None]
        self.links = {j.get("joint1"): np.fromstring(j.get("polycoef"), sep=" ")
                      for j in tree.findall("equality/joint") if j.get("joint2") == "left_finger_joint"}
        self.key = model.key("observe").id
        self.moving_base = tree.find(".//joint[@name='evaluation_y']") is not None

    def settle(self, poses):
        """Settle an independent fixture for 0.8 simulation seconds and check reset drift."""
        mj.mj_resetDataKeyframe(self.model, self.data, self.key)
        starts = {}
        for name, (x, y, yaw) in poses.items():
            q = self.data.joint(name + "_free").qpos
            q[:2] = (x, y)
            a = np.deg2rad(yaw) / 2
            q[3:] = (np.cos(a), 0, 0, np.sin(a))
            starts[name] = q[:3].copy()
        mj.mj_step(self.model, self.data, nstep=round(0.8 / self.model.opt.timestep))
        mj.mj_forward(self.model, self.data)
        drift = max(np.linalg.norm(self.data.body(n).xpos - xyz) for n, xyz in starts.items())
        if not np.isfinite(drift) or drift > 0.008:
            raise ValueError(f"Unstable fixture with reset drift {drift:.5f} m.")
        return float(drift * 1000)

    def masks(self):
        """Return visible per-body reference masks from the wrist z-buffer."""
        renderer = self.renderer
        renderer.update_scene(self.data, camera="wrist_camera")
        renderer.enable_segmentation_rendering()
        try:
            ids = renderer.render()
            valid = (ids[:, :, 1] == mj.mjtObj.mjOBJ_GEOM) & (ids[:, :, 0] >= 0)
            bodies = np.full(valid.shape, -1, dtype=int)
            bodies[valid] = self.model.geom_bodyid[ids[:, :, 0][valid]]
            return {name: bodies == self.model.body(name).id for name in self.names}
        finally:
            renderer.disable_segmentation_rendering()

    def observation(self):
        """Render camera data independently of the instance masks used by the scorer."""
        from ..interfaces import Observation

        renderer = self.renderer
        renderer.update_scene(self.data, camera="wrist_camera")
        rgb = renderer.render().copy()
        renderer.enable_depth_rendering()
        try:
            depth = renderer.render().copy()
        finally:
            renderer.disable_depth_rendering()
        camera = self.data.cam("wrist_camera")
        h, w = depth.shape
        fy = h / (2 * np.tan(np.deg2rad(self.model.cam_fovy[camera.id]) / 2))
        k = np.array([[fy, 0, (w - 1) / 2], [0, fy, (h - 1) / 2], [0, 0, 1]])
        pose = np.eye(4)
        pose[:3, :3] = camera.xmat.reshape(3, 3) @ np.diag([1, -1, -1])
        pose[:3, 3] = camera.xpos
        return Observation(rgb, depth, k, int(self.data.time * 1e9), "wrist_camera_optical_frame",
                           "dummy_link", pose)

    def restore(self, state, t):
        """Restore the closest measured joints and object poses, without simulating motion."""
        arm = state["arm"]
        if not len(arm):
            raise ValueError("No measured joints for replay.")
        sample = arm[nearest_index(arm[:, 0], t)]
        if abs(sample[0] - t) > 0.05 or not np.isfinite(sample).all():
            raise ValueError("No aligned arm sample for replay.")
        for key, q in zip(state["joints"], sample[1:], strict=True):
            self.data.joint(str(key)).qpos[0] = q
        for key, coefficients in self.links.items():
            self.data.joint(key).qpos[0] = np.polynomial.polynomial.polyval(sample[-1], coefficients)
        if self.moving_base:
            base = state["world_from_base"]
            if not len(base):
                raise ValueError("Missing base samples for replay.")
            pose = base[nearest_index(base[:, 0], t)]
            if abs(pose[0] - t) > .05:
                raise ValueError("No aligned base sample for replay.")
            self.data.joint("evaluation_y").qpos[0] = pose[2]
            self.data.joint("evaluation_yaw").qpos[0] = 2 * np.arctan2(pose[7], pose[4])
        for key in self.names:
            # Do not apply the base transform twice or move objects relative to the table.
            trace = state.get("world_" + key, state[key])
            pose = trace[nearest_index(trace[:, 0], t)]
            if abs(pose[0] - t) > 0.05:
                raise ValueError("No aligned object sample for replay.")
            self.data.joint(key + "_free").qpos[:] = pose[1:]
        mj.mj_forward(self.model, self.data)

    def review(self, directory, target, video=False):
        """Measure raw mask quality on recorded frames and optionally render a failure clip."""
        with np.load(directory / "reference.npz", allow_pickle=False) as recorded:
            state = dict(recorded)
        metrics = {}
        if (directory / "selection.npz").exists():
            with np.load(directory / "selection.npz", allow_pickle=False) as observed:
                self.restore(state, float(observed["stamp_ns"]) / 1e9)
                camera = self.data.cam("wrist_camera")
                measured = observed["planning_from_camera"]
                delta = np.linalg.norm(camera.xpos - measured[:3, 3])
                axes = camera.xmat.reshape(3, 3) @ np.diag([1, -1, -1])
                if delta > 0.002 or np.linalg.norm(axes - measured[:3, :3]) > 0.01:
                    raise ValueError("Recorded wrist pose disagrees with the reconstructed camera.")
                truth = self.masks()[target]
                metrics = mask_metrics(observed["mask"], truth)
                comparison(observed["rgb"], observed["depth_m"], observed["mask"], truth,
                           directory / "selection.png")
        if video:
            self.video(directory, state)
        return metrics

    def video(self, directory, state):
        """Encode a bounded side-by-side overview and wrist replay of a measured attempt."""
        arm = state["arm"]
        if not len(arm):
            raise ValueError("No measured joints for replay.")
        trace = state[self.names[0]]
        begin, end = max(arm[0, 0], trace[0, 0]), min(arm[-1, 0], trace[-1, 0])
        if end <= begin:
            raise ValueError("No shared recording interval.")
        # Skip nearly static inference waits and limit long attempts to 120 frames.
        moving = np.flatnonzero(np.any(np.abs(arm[:, 1:] - arm[0, 1:]) > 0.01, axis=1))
        begin = max(begin, arm[moving[0], 0] - 0.6 if moving.size else end - 1)
        frames = np.linspace(begin, end, max(2, min(120, int((end - begin) * 8))))
        view = mj.MjvCamera()
        mj.mjv_defaultCamera(view)
        view.lookat[:] = [0.36, -0.06, 0.12]
        view.distance, view.azimuth, view.elevation = 1.18, 150, -42
        w, h = self.model.cam_resolution[self.model.cam("wrist_camera").id]
        dest = directory / "replay.mp4"
        tmp = directory / ".replay.partial.mp4"
        cmd = ["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
               "-s", f"{2*w}x{h}", "-r", "8", "-i", "-", "-c:v", "libx264", "-threads", "2",
               "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(tmp)]
        try:
            with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
                with proc.stdin:
                    for t in frames:
                        self.restore(state, t)
                        self.renderer.update_scene(self.data, camera=view)
                        world = self.renderer.render().copy()
                        self.renderer.update_scene(self.data, camera="wrist_camera")
                        proc.stdin.write(np.hstack((world, self.renderer.render())).tobytes())
                if proc.wait():
                    raise RuntimeError("Could not encode replay.")
            tmp.replace(dest)
        finally:
            tmp.unlink(missing_ok=True)
