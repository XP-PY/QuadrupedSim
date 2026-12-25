"""Replay frozen D1 Max motor profiles on identical floating-base ground windows."""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from rl_locomotion import RESULTS, ROBOT_DIR
from rl_locomotion.calibration.transfer import evaluate_transfer


def main() -> None:
    """Score all fixed profiles on the same windows and save a new JSON report."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, default=RESULTS.parent / "result_from_D1",
                        help="Root of the dated motor capture archive.")
    parser.add_argument("--mapping", type=Path, default=ROBOT_DIR / "d1_max_display_mapping.yaml",
                        help="Recorded directions and offsets for all 16 joints.")
    parser.add_argument("--jobs", type=int, default=4, help="Number of simulation workers.")
    parser.add_argument("--output", type=Path, required=True, help="New JSON report path.")
    args = parser.parse_args()
    chart = args.output.with_suffix(".html")
    if args.jobs < 1 or args.output.suffix != ".json" or args.output.exists() or chart.exists():
        parser.error("Provide a new report path and a positive worker count.")
    evaluate_transfer(args.archive, args.mapping, args.output, jobs=args.jobs)


if __name__ == "__main__":
    main()
