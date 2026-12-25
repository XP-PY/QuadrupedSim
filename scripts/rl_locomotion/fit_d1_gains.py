"""Estimate effective D1 Max gains from a rosbag2 trial with MC motion IDs.

Use disjoint --fit-window START END arguments in seconds from the first paired
feedback receipt. All other eligible samples are held out. Never edits the YAML.
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from rl_locomotion.calibration.gains import fit_gains


def main() -> None:
    """Fit one trial and save a new JSON report without changing drive settings."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True, type=Path, help="Path to trial_*/bag.")
    parser.add_argument(
        "--fit-window",
        nargs=2,
        type=float,
        action="append",
        metavar=("START", "END"),
        required=True,
        help="Fit interval in seconds. Repeat for additional intervals.",
    )
    parser.add_argument("--output", required=True, type=Path, help="New JSON report path.")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new --output file to preserve existing results.")
    fit_gains(args.bag, args.fit_window, args.output)


if __name__ == "__main__":
    main()
