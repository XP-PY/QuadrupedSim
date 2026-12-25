"""Fit and validate isolated D1 Max Sim2Motor drives from saved UDP pulses."""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from rl_locomotion import RESULTS
from rl_locomotion.calibration.udp import fit_pulses


def main() -> None:
    """Fit the December four-axis trial set, or verify the saved calibration."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", type=Path, default=RESULTS / "udp_capture",
                        help="Directory containing the four original SQLite trials.")
    parser.add_argument("--output", type=Path, required=True, help="New report directory.")
    parser.add_argument("--verify", action="store_true", help="Replay saved parameters without fitting.")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new output directory.")
    fit_pulses(args.capture, args.output, verify=args.verify)


if __name__ == "__main__":
    main()
