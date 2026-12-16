"""Calibrate and replay D1 Max captures with MuJoCo forward kinematics.

Install src/rl_locomotion/requirements-replay.txt, FFmpeg and Noto Sans CJK.
Example from the repository root:
    python scripts/rl_locomotion/replay_d1_motion.py \\
        --capture-root results/result_from_D1/d1_max_motor_capture
"""

import argparse
import os
import subprocess
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")

import mujoco as mj
import numpy as np
import trimesh
import yaml
from PIL import Image, ImageDraw, ImageFont
from scipy.interpolate import interp1d
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from rl_locomotion.kinematics import (
    LEGS,
    ROBOT_DIR,
    WHEELS,
    Motion,
    calibrate,
    joint_ids,
    read_motion,
)

INK = "#101820"
PANEL = "#1A2733"
WHITE = "#F3F7FB"
MUTED = "#AABCCD"
TEAL = "#5DE3CA"
GOLD = "#FFBE71"
FPS = 24
VIEW = (936, 564)


def scene() -> mj.MjModel:
    """Simplify only visual triangles in memory, preserving joints and collisions."""
    spec = mj.MjSpec.from_file(str(ROBOT_DIR / "scene.xml"))
    for mesh in spec.meshes:
        shape = trimesh.load_mesh(ROBOT_DIR / "meshes" / mesh.file)
        count = 36000 if mesh.name == "BASE_LINK" else 4500
        if mesh.name.endswith("_FOOT_LINK"):
            count = 8500
        if len(shape.faces) > count:
            # Merge duplicated STL vertices first to preserve connected surfaces.
            shape.merge_vertices(merge_norm=True, merge_tex=True)
            shape = shape.simplify_quadric_decimation(face_count=count, aggression=4)
            mesh.file = mesh.content_type = ""
            mesh.uservert = shape.vertices.ravel().tolist()
            mesh.userface = shape.faces.ravel().tolist()
    spec.visual.quality.offsamples = 2
    spec.visual.quality.shadowsize = 1024
    spec.visual.global_.fovy = 38
    # A spoke on the outer face makes rotation visible on uniform tire meshes.
    for leg, side in zip(LEGS, (-1, 1, -1, 1), strict=True):
        spec.body(leg + "_FOOT_LINK").add_geom(
            type=mj.mjtGeom.mjGEOM_CAPSULE,
            fromto=[0.012, side * 0.034, 0, 0.076, side * 0.034, 0],
            size=[0.005, 0, 0],
            contype=0,
            conaffinity=0,
            density=0,
            group=1,
            rgba=[0.13, 0.87, 0.73, 1],
        )
    model = spec.compile()
    model.opt.disableflags |= int(mj.mjtDisableBit.mjDSBL_CONTACT)
    model.vis.headlight.diffuse[:] = 0.32
    model.vis.headlight.ambient[:] = 0.43
    model.light_diffuse[:] = 0.44
    model.mat_reflectance[:] = 0
    model.light_dir[0] = [-0.18, 0.13, -1]
    model.vis.map.shadowscale = 1.6
    model.vis.map.shadowclip = 2.5
    model.vis.map.znear = 0.02
    model.vis.map.zfar = 18
    return model


def font(size: int, *, chinese: bool = False) -> ImageFont.FreeTypeFont:
    """Use system fonts for Chinese labels and fixed-width telemetry."""
    family = "Noto Sans CJK SC" if chinese else "DejaVu Sans Mono"
    match = subprocess.check_output(["fc-match", "-f", "%{file}", family], text=True)
    if chinese and "NotoSansCJK" not in match:
        raise RuntimeError("Install Noto Sans CJK to render the replay labels.")
    return ImageFont.truetype(match, size, index=2 if chinese and match.endswith(".ttc") else 0)


class Overlay:
    """Compose a real-time camera view, a plan view and measured wheel speeds."""

    def __init__(self, motion: Motion, number: int, speed: np.ndarray) -> None:
        """Pre-render fixed labels and scale the map to the recorded path."""
        self.background = Image.new("RGB", (1280, 720), INK)
        draw = ImageDraw.Draw(self.background)
        self.numeric = font(18)
        self.small = font(15)
        label = font(18, chinese=True)
        draw.rounded_rectangle((24, 26, 31, 58), 3, fill=TEAL)
        draw.text((44, 41), "D1 MAX", font=font(30), fill=WHITE, anchor="lm")
        draw.text((180, 40), "关节运动回放", font=font(25, chinese=True), fill=WHITE, anchor="lm")
        draw.text((365, 42), "实测关节角   /   候选坐标映射", font=label, fill=MUTED, anchor="lm")
        draw.text(
            (1256, 42),
            f"TRIAL  {number:02d}    /    1.0x",
            font=self.numeric,
            fill=TEAL,
            anchor="rm",
        )
        draw.rounded_rectangle((980, 84, 1256, 350), 14, fill=PANEL)
        draw.text((1000, 110), "机身轨迹", font=label, fill=WHITE, anchor="lm")
        draw.text((1236, 111), "KISS-SLAM", font=self.small, fill=MUTED, anchor="rm")
        xy = motion.base[:, :2] * [1, -1]
        scale = np.min([214, 142] / np.maximum(np.ptp(xy, axis=0), 0.01))
        self.path = (xy - (xy.max(0) + xy.min(0)) / 2) * scale + [1118, 218]
        self.route = [tuple(p) for p in self.path[::10]]
        for x in range(1003, 1241, 23):
            for y in range(145, 304, 23):
                draw.point((x, y), fill="#627486")
        draw.line(self.route, fill="#455968", width=3)
        draw.text((1000, 322), "前向速度", font=label, fill=MUTED, anchor="lm")
        draw.rounded_rectangle((980, 366, 1256, 648), 14, fill=PANEL)
        draw.text((1000, 394), "轮端角速度", font=label, fill=WHITE, anchor="lm")
        draw.text((1236, 395), "rad/s", font=self.small, fill=MUTED, anchor="rm")
        self.limit = max(3.0, np.max(abs(speed)))
        for j, name in enumerate(("右前", "左前", "右后", "左后")):
            y = 436 + j * 43
            draw.text((1000, y - 1), name, font=label, fill=WHITE, anchor="lm")
            draw.line((1053, y, 1161, y), fill="#40505E", width=4)
            draw.line((1107, y - 7, 1107, y + 7), fill=MUTED, width=1)
        draw.line((999, 591, 1237, 591), fill="#364B5D")
        draw.text((1000, 618), "机身高度", font=label, fill=MUTED, anchor="lm")
        draw.line((24, 684, 958, 684), fill="#394C59", width=5)

    def frame(self, image: np.ndarray, motion: Motion, i: int, speed: np.ndarray) -> Image.Image:
        """Draw the synchronized pose marker and signed wheel rates."""
        frame = self.background.copy()
        frame.paste(Image.fromarray(image), (24, 84))
        draw = ImageDraw.Draw(frame)
        x, y = self.path[i]
        draw.line(self.route[: i // 10 + 1] + [(x, y)], fill=TEAL, width=3)
        angle = -motion.base[i, 5] + np.array([0, 2.48, -2.48])
        arrow = np.column_stack((np.cos(angle), np.sin(angle))) * [[12], [8], [8]] + [x, y]
        draw.polygon([tuple(point) for point in arrow], fill=GOLD, outline=INK)
        draw.text(
            (1236, 324), f"{motion.forward[i]:+.2f} m/s", font=self.numeric, fill=TEAL, anchor="rm"
        )
        for j, value in enumerate(speed):
            y = 436 + j * 43
            color = TEAL if value >= 0 else GOLD
            draw.line((1107, y, 1107 + 54 * value / self.limit, y), fill=color, width=6)
            draw.text((1236, y), f"{value:+.2f}", font=self.numeric, fill=WHITE, anchor="rm")
        draw.text(
            (1236, 619),
            f"{motion.base[i, 2] * 1000:.0f} mm",
            font=self.numeric,
            fill=WHITE,
            anchor="rm",
        )
        t = motion.time[i] - motion.time[0]
        total = np.ptp(motion.time)
        draw.line((24, 684, 24 + 934 * t / total, 684), fill=TEAL, width=5)
        draw.text(
            (1256, 684),
            f"{t:06.2f}   /   {total:06.2f} s",
            font=self.numeric,
            fill=WHITE,
            anchor="rm",
        )
        return frame


def render(
    model: mj.MjModel,
    motion: Motion,
    sign: np.ndarray,
    offset: np.ndarray,
    number: int,
    path: Path,
) -> None:
    """Stream synchronized frames at original speed to a local H.264 encoder."""
    data = mj.MjData(model)
    ids = joint_ids(model)
    options = mj.MjvOption()
    options.geomgroup[3:] = 0
    camera = mj.MjvCamera()
    camera.distance = 1.69
    camera.elevation = -22
    frame_times = np.arange(motion.time[0], motion.time[-1], 1 / FPS)
    indices = np.searchsorted((motion.time[1:] + motion.time[:-1]) / 2, frame_times)
    angles = motion.q * sign + offset
    samples = interp1d(motion.time, np.column_stack((motion.base, angles)), axis=0)(frame_times)
    rotations = Rotation.from_euler("xyz", samples[:, 3:6]).as_quat(scalar_first=True)
    speed = motion.dq[:, WHEELS] * sign[WHEELS]
    overlay = Overlay(motion, number, speed)
    command = [
        "ffmpeg",
        "-nostdin",
        "-hide_banner",
        "-loglevel",
        "error",
        "-n",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        "1280x720",
        "-r",
        str(FPS),
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-threads",
        "4",
        "-preset",
        "veryfast",
        "-crf",
        "17",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(path),
    ]
    with (
        mj.Renderer(model, VIEW[1], VIEW[0]) as renderer,
        subprocess.Popen(command, stdin=subprocess.PIPE) as encoder,
    ):
        for row, r, i in zip(samples, rotations, indices, strict=True):
            # Keep the shadow volume centered during long traversals.
            model.light_pos[0] = row[:3] + [0.5, -0.5, 1.8]
            model.stat.center[:2] = row[:2]
            data.joint("floating_base").qpos[:] = np.concatenate((row[:3], r))
            data.qpos[model.jnt_qposadr[ids]] = row[6:]
            mj.mj_forward(model, data)
            camera.lookat[:] = [row[0], row[1], 0.30]
            camera.azimuth = 118 + np.degrees(row[5])
            renderer.update_scene(data, camera=camera, scene_option=options)
            frame = overlay.frame(renderer.render(), motion, i, speed[i])
            encoder.stdin.write(frame.tobytes())
    if encoder.returncode:
        raise RuntimeError(f"Video encoder failed for {path}.")
    print(f"Exported {path.name} ({len(frame_times)} frames at {FPS} fps).", flush=True)


def main() -> None:
    """Infer one mapping for the recordings and export kinematic replays."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--capture-root",
        required=True,
        type=Path,
        help="Directory with trial_*/bag ROS 2 captures.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT / "results/rl_locomotion/d1_max_replay",
        help="Output directory for the candidate mapping and MP4 files.",
    )
    args = parser.parse_args()
    bags = sorted(args.capture_root.glob("trial_*/bag"))
    if not bags:
        parser.error(f"No recordings under {args.capture_root}.")
    paths = [args.output / (bag.parent.name + ".mp4") for bag in bags]
    report_path = args.output / "joint_mapping.yaml"
    if any(path.exists() for path in [*paths, report_path]):
        parser.error("Output files already exist. Choose a fresh --output directory.")
    motions = [read_motion(bag) for bag in bags]
    model = scene()
    sign, offset, report = calibrate(model, motions)
    args.output.mkdir(parents=True, exist_ok=True)
    report_path.write_text(yaml.safe_dump(report, sort_keys=False), encoding="utf-8")
    for number, (motion, path) in enumerate(zip(motions, paths, strict=True), 1):
        print(motion.trial, report["trials"][motion.trial], flush=True)
        render(model, motion, sign, offset, number, path)


if __name__ == "__main__":
    main()
