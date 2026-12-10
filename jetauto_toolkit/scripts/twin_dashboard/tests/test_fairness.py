"""The lock must not always favour the real robot (car 0). Nov 28 hardware-bias audit.

Runs floor_intersection_4 with a modelled real robot (fairness_check.RobotModel), all cars starting
together: with fresh seeds and async clock offsets the first car into the box must vary. The full
statistics (shares, confidence intervals, chi-square) come from `python3 fairness_check.py`.
"""
import random
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))

fc = pytest.importorskip("fairness_check")


def _repo_or_skip():
    try:
        return fc.repo()
    except SystemExit:
        pytest.skip("CSCI-513 code (coord_core, fastsim) not found")


def test_robot_does_not_always_go_first():
    _repo_or_skip()
    rng = random.Random(7)
    firsts = [fc.first_in_box("floor_intersection_4", rng.getrandbits(32), True, rng) for _ in range(10)]
    assert None not in firsts, firsts
    assert firsts.count(0) < len(firsts), f"the robot went first in every run: {firsts}"
    assert len(set(firsts)) >= 2, f"always the same car first: {firsts}"
