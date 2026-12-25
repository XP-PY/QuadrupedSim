"""Configuration and run artifacts shared by the policy runners."""

import json
import subprocess
from contextlib import contextmanager
from pathlib import Path

import yaml

from .tasks import RUNNERS


def load_config(path: Path) -> dict:
    """Read a task and PPO configuration before allocating any workers."""
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(config, dict) or set(config) != {"task", "seed", "env", "training", "ppo"}:
        raise ValueError("Expected task, seed, env, training and ppo sections.")
    if config["task"] not in RUNNERS:
        raise ValueError(f"Unknown task. Available tasks: {', '.join(RUNNERS)}")
    return config


def report(path: Path, values: dict) -> None:
    """Save a new machine-readable report without replacing an existing file."""
    with path.open("x", encoding="utf-8") as stream:
        json.dump(values, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(f"Saved {path}")


@contextmanager
def video_stream(path: Path | None, dt: float):
    """Stream 640 by 360 RGB frames to FFmpeg and finalize the MP4 on exit."""
    if path is None:
        yield None
        return
    command = [
        "ffmpeg", "-v", "error", "-n", "-f", "rawvideo", "-pixel_format", "rgb24",
        "-video_size", "640x360", "-framerate", str(1 / dt), "-i", "pipe:0",
        "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path),
    ]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        try:
            yield encoder.stdin
        finally:
            encoder.stdin.close()
        if encoder.wait() != 0:
            raise RuntimeError("FFmpeg could not encode the policy video.")
