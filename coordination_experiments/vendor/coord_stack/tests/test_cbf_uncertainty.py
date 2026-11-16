"""Velocity uncertainty must bound physical relative velocities consistently."""

import math

import numpy as np
import pytest

from coord_core.cbf.barriers import encounter_row, robust_encounter_row
from coord_core.cbf_api import CbfStatus, EgoState, PeerView, cbf_filter
from coord_core.config import load_params


def test_delayed_stationary_pair_does_not_invent_negative_tangent_energy():
    zero = np.zeros(2)
    args = (zero, zero, np.array([1., 0.]), zero, .8, .8, .7, 1.)
    _, old_c, _ = encounter_row(*args, dv_extra=.35)
    _, new_c, _ = robust_encounter_row(*args, dv_extra=.35)
    assert old_c < 0 < new_c


@pytest.mark.parametrize("clearance", [.4, 1.2])
def test_robust_row_bounds_every_sampled_velocity_in_error_ball(clearance):
    rng = np.random.default_rng(17)
    pi, pj = np.array([.1, -.2]), np.array([.9, .3])
    vi, vj = np.array([.2, -.1]), np.array([-.15, .3])
    delta = .45
    g, c, h = robust_encounter_row(pi, vi, pj, vj, .8, .6, clearance, 1., delta)
    for _ in range(500):
        angle, radius = rng.uniform(-math.pi, math.pi), delta * np.sqrt(rng.uniform())
        error = radius * np.array([np.cos(angle), np.sin(angle)])
        true_g, true_c, true_h = encounter_row(pi, vi, pj, vj + error, .8, .6, clearance, 1.)
        np.testing.assert_allclose(g, true_g)
        assert c <= true_c + 1e-12
        assert h <= true_h + 1e-12


def test_zero_uncertainty_matches_original_row():
    rng = np.random.default_rng(5)
    for _ in range(100):
        pi, vi, pj, vj = rng.normal(size=(4, 2))
        original = encounter_row(pi, vi, pj, vj, .8, .8, .5, 1.)
        corrected = robust_encounter_row(pi, vi, pj, vj, .8, .8, .5, 1.)
        np.testing.assert_allclose(corrected[0], original[0], atol=1e-12)
        np.testing.assert_allclose(corrected[1:], original[1:], atol=1e-12)


def test_stopped_lane_cannot_claim_feasible_reverse_acceleration():
    params = load_params(overrides={"cbf.backend": "lane_qp"})
    ego = EgoState(0., 0., 0., 0., 0., 0, 0.)
    peer = PeerView(1, (.4, -.9), (0., 0.), .2, .15, .041625, True, accel_bound=3.7)
    _, status, diag = cbf_filter(ego, [peer], (.5, 0.), None, params)
    assert status is CbfStatus.INFEASIBLE_FALLBACK
    assert diag["accel_interval"][0] >= 0
    assert "encounter1" in diag["blocking"]
    assert all(row.get("tangent_sq_lower", 0) >= 0 for row in diag["rows"])
