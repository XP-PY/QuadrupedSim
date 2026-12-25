"""Compare independent wheel predictions against D1 Max ROS 2 recordings.

Install src/rl_locomotion/requirements/calibration.txt in the project environment.
Run from the repository root after generating the joint mapping:
    python scripts/rl_locomotion/analyze_d1_wheels.py --capture-root "$CAPTURE_ROOT"
The first trial in name order is used for calibration only. The remaining
recordings are held out for the two resistance estimates.
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from rl_locomotion import RESULTS
from rl_locomotion.calibration.wheel_analysis import analyze_wheels


def main() -> None:
    """Fit on the first capture, freeze both alternatives and evaluate each trial."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture-root", type=Path, required=True, help="Parent of trial_*/bag.")
    parser.add_argument(
        "--mapping",
        type=Path,
        default=RESULTS / "d1_max_replay/joint_mapping.yaml",
        help="Candidate coordinates from replay_d1_motion.py.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=RESULTS / "d1_max_wheels",
        help="Destination for the report and data files.",
    )
    args = parser.parse_args()
    bags = sorted(args.capture_root.glob("trial_*/bag"))
    if len(bags) < 2:
        parser.error("Provide a calibration recording and at least one validation recording.")
    if args.output.exists() and any(args.output.iterdir()):
        parser.error("Choose a new --output directory to preserve existing results.")
    analyze_wheels(bags, args.mapping, args.output)


if __name__ == "__main__":
    main()
