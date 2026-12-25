"""Wheel-legged locomotion simulation and control."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ROBOT_DIR = ROOT / "sim/robots/d1_max"
RESULTS = ROOT / "results/rl_locomotion"
