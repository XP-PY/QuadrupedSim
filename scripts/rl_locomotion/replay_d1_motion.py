"""Calibrate and replay D1 Max captures with MuJoCo forward kinematics.

Install src/rl_locomotion/requirements/calibration.txt, FFmpeg and Noto Sans CJK.
Example from the repository root:
    python scripts/rl_locomotion/replay_d1_motion.py \\
        --capture-root results/result_from_D1/20261216/d1_max_motor_capture
"""

import argparse
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from rl_locomotion import RESULTS
from rl_locomotion.calibration.replay import export_replays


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
        default=RESULTS / "d1_max_replay",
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
    export_replays(bags, paths, report_path)


if __name__ == "__main__":
    main()
