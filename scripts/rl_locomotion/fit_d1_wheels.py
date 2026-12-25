"""Fit D1 Max wheel resistance and test dynamic and contact parameters offline.

The short and mixed runs provide calibration data. Validation bags are
scored only after all candidates have been selected. No model files are edited.
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from rl_locomotion import RESULTS
from rl_locomotion.calibration.ground import fit_ground


def main() -> None:
    """Run the four-recording benchmark and write a new report without overwriting."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--archive",
        type=Path,
        default=RESULTS.parent / "result_from_D1",
        help="Parent of the 20261216 and 20261218 capture directories.",
    )
    parser.add_argument(
        "--mapping",
        type=Path,
        default=RESULTS / "d1_max_replay/joint_mapping.yaml",
        help="Joint mapping generated from the December 16 recordings.",
    )
    parser.add_argument("--jobs", type=int, default=4, help="Number of CPU workers.")
    parser.add_argument("--output", type=Path, required=True, help="New JSON report path.")
    args = parser.parse_args()
    if args.output.exists() or args.jobs < 1:
        parser.error("Provide a new output path and a positive number of workers.")
    fit_ground(args.archive, args.mapping, args.output, jobs=args.jobs)


if __name__ == "__main__":
    main()
