"""Controls-handoff integration: lane feasibility, scheduler, uncertainty and faults."""

import math
from dataclasses import replace

import pytest

from coord_core.cbf_api import CbfStatus, EgoState, PeerView, StopLine, cbf_filter
from coord_core.config import load_params
from coord_core.messages import CarState
from coord_core.peer_table import PeerTable
from fastsim.metrics import compute
from fastsim.scenarios import load_scenario
from fastsim.world import run_once

P = load_params(overrides={"cbf.backend": "lane_qp"})


def ego(v=0.3, yaw=0.0):
    return EgoState(0.0, 0.0, yaw, v, 0.0, 0, 0.0)


def peer(p=(1.5, 0.0), v=(0.0, 0.0), **kw):
    return replace(PeerView(1, p, v, 0.2, 0.0, 0.0, True, accel_bound=3.7), **kw)


def test_backend_is_explicit_and_validated():
    assert load_params().cbf.backend == "legacy"
    with pytest.raises(ValueError):
        load_params(overrides={"cbf.backend": "typo"})


def test_lane_qp_passes_nominal_and_enforces_actuator_limits():
    u, status, diag = cbf_filter(ego(), [], (0.2, 0.1), None, P)
    assert u == (0.2, 0.1) and status is CbfStatus.OK
    assert diag["backend"] == "lane_qp"
    assert cbf_filter(ego(), [], (10., 0.), None, P)[0][0] == P.vehicle.a_max


def test_imported_following_barrier_actually_changes_control():
    u, status, diag = cbf_filter(ego(), [peer(p=(1., 0.))], (.5, 0.), None, P)
    assert u[0] < 0 and status is CbfStatus.ACTIVE
    assert "follow1" in diag["active"]
    legacy = load_params()
    assert cbf_filter(ego(), [peer(p=(1., 0.))], (.5, 0.), None, legacy)[0][0] > u[0]


@pytest.mark.parametrize("overrides", [{"cbf.transfer_eps": -1.},
                                      {"cbf.transfer_eps": math.nan},
                                      {"rates.odom_timeout_s": 0.},
                                      {"rates.odom_timeout_s": math.inf}])
def test_invalid_integration_config_is_rejected(overrides):
    with pytest.raises(ValueError):
        load_params(overrides=overrides)


@pytest.mark.parametrize("yaw", [0., math.pi / 2, math.pi])
def test_projected_rows_hold_for_rotated_lane(yaw):
    nb = peer(p=(1.5 * math.cos(yaw), 1.5 * math.sin(yaw)))
    u, status, diag = cbf_filter(ego(yaw=yaw), [nb], (0.5, 0.), None, P)
    assert status is not CbfStatus.INFEASIBLE_FALLBACK
    assert diag["rows"]
    assert all(row["g"] * u[0] <= row["c"] + 1e-8 for row in diag["rows"])


def test_scheduler_stop_line_remains_hard_with_imported_rows():
    s, v = 0., P.vehicle.v_max
    for _ in range(200):
        state = replace(ego(v), x=s, s=s)
        u, _, diag = cbf_filter(state, [peer(p=(20., 0.))], (0.5, 0.), StopLine(0, 2.), P)
        new_v = max(0., min(P.vehicle.v_max, v + u[0] * P.dt))
        s += (v + new_v) / 2 * P.dt
        v = new_v
        assert s < 2.
    assert v < .01


def test_unknown_approaching_peer_brakes_even_outside_old_lost_radius():
    nb = peer(p=(2., 0.), v=(-.5, 0.), tau=1., known=False)
    u, _, diag = cbf_filter(ego(), [nb], (.3, 0.), None, P)
    assert u[0] == -P.vehicle.a_brake
    assert diag["lost_brake"] and diag["reason"] == "unknown_peer"


def test_peer_table_predicts_once_and_carries_magnitude_bound():
    table = PeerTable(0)
    msg = CarState(1, 1, 0., (2., 0.), (-.3, 0.), 3.7, .2, math.pi, 0, 2.)
    table.update(msg, 0.)
    nb, = table.views(.2, P)
    age = .2 + P.network.clock_eps
    assert nb.p[0] == pytest.approx(2. - .3 * age)
    assert nb.margin == pytest.approx(.5 * 3.7 * age ** 2)
    assert nb.accel_bound == 3.7
    before = nb.p
    cbf_filter(ego(), [nb], (.3, 0.), None, P)
    assert nb.p == before


def test_future_peer_state_is_unknown():
    table = PeerTable(0)
    table.update(CarState(1, 1, 5., (2., 0.), (-.3, 0.), 3.7, .2, math.pi, 0, 2.), 0.)
    nb, = table.views(0., P)
    assert not nb.known
    assert cbf_filter(ego(), [nb], (.3, 0.), None, P)[0][0] < 0


@pytest.mark.parametrize("nb", [peer(p=(0., 0.)), peer(p=(math.nan, 0.)), peer(margin=-1.)])
def test_invalid_or_coincident_peer_falls_back(nb):
    u, status, diag = cbf_filter(ego(), [nb], (.3, 0.), None, P)
    assert u[0] == -P.vehicle.a_brake
    assert status is CbfStatus.INFEASIBLE_FALLBACK and diag["infeasible"]


@pytest.mark.parametrize("scenario", ["intersection_4", "intersection_N", "corridor_2", "merge_2"])
def test_integrated_scheduler_and_cbf_with_delay(scenario):
    metrics = compute(run_once(load_scenario(scenario), P, seed=3,
                               delay="lognormal:0.1,0.3", loss="ge:0.006,0.3"))
    assert metrics["collisions"] == 0
    assert metrics["mutex_violations"] == 0
    assert metrics["violations"] == 0


@pytest.mark.parametrize("scenario", ["intersection_4", "intersection_N", "corridor_2", "merge_2"])
def test_integrated_scheduler_and_cbf_complete_without_delay(scenario):
    metrics = compute(run_once(load_scenario(scenario), P, seed=3))
    assert metrics["collisions"] == metrics["violations"] == 0
    assert metrics["mutex_violations"] == 0
    assert not metrics["deadlock"]


@pytest.mark.xfail(strict=True, reason="CBF-02: pre-fix encounter row reproduces exclusion; see CBF_INTEGRATION.md")
def test_delayed_queued_cars_retain_region_exclusion(monkeypatch):
    from coord_core.cbf.barriers import encounter_row
    # Freeze the original controller stimulus while the scheduler owner investigates.
    monkeypatch.setattr("coord_core.cbf.lane.robust_encounter_row", encounter_row)
    metrics = compute(run_once(load_scenario("intersection_N"), P, seed=1,
                               delay="lognormal:0.1,0.3", loss="ge:0.006,0.3"))
    assert metrics["mutex_violations"] == 0
