#!/usr/bin/env python3
"""Keep the original office-only command available for previous experiments."""

import sys

from build_mvsim_scene import main


if __name__ == "__main__":
    main(["office", *sys.argv[1:]])
