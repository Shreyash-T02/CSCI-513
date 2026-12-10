"""Metrics on hand-built logs: a known collision, a known deadlock and a clean run."""

import math

import pytest

from coord_core.config import load_params
from coord_core.lock.regions import Region
from fastsim.channel import ChannelStats
from fastsim.metrics import compute
from fastsim.scenarios import CarSpec, Scenario
from fastsim.world import LOG_COLUMNS, RunLog

P = load_params()
DT = P.dt


def make_log(traj, finished_at, cbf="OK"):
    """traj: list over steps of [(x, y, s, v, active), ...] per car."""
    n = len(traj[0])
    scen = Scenario("hand", 10.0, {}, [Region(0, {0: (5.0, 7.0), 1: (5.0, 7.0)}, 0.3)],
                    [CarSpec(i, i, 0.0, 0.0, 0.5) for i in range(n)], {})
    log = RunLog(scen, P, "full", 0, DT, rows={k: [] for k in LOG_COLUMNS})
    for k, cars in enumerate(traj):
        for i, (x, y, s, v, active) in enumerate(cars):
            row = dict(t=k * DT, car=i, path=i, s=s, v=v, x=x, y=y, a=0.0, active=active,
                       finished=not active, lock_state="IDLE", fail_safe=False, cbf=cbf,
                       min_h_belief=math.inf)
            for key in LOG_COLUMNS:
                log.rows[key].append(row[key])
    log.finished_at = finished_at
    log.channel = ChannelStats()
    return log


def test_clean_run():
    steps = 100
    # Car 1 is already past the region (s > 7) for the whole run.
    traj = [[(0.05 * k, 0.0, 0.05 * k, 1.0, True), (0.05 * k, 5.0, 20 + 0.05 * k, 1.0, True)]
            for k in range(steps)]
    m = compute(make_log(traj, {0: 5.0, 1: 5.0}))
    assert m["collisions"] == 0 and m["violations"] == 0
    assert m["min_h"] == pytest.approx(5.0 - 0.4 - 0.3)
    assert not m["deadlock"] and m["all_finished"]
    assert m["time_to_clear"] == 5.0
    assert m["mutex_violations"] == 0.0


def test_known_collision_counts_once_per_episode():
    # Car 1 sits at x=1; car 0 drives through it once.
    traj = [[(0.02 * k, 0.0, 0.02 * k, 0.4, True), (1.0, 0.0, 6.0, 0.0, True)]
            for k in range(100)]
    m = compute(make_log(traj, {0: 2.0, 1: 2.0}))
    assert m["collisions"] == 1
    assert m["violations"] == 1
    assert m["min_h"] < 0


def test_known_deadlock_and_mutex():
    # Both cars parked inside the region for the whole run, nobody finishes.
    traj = [[(0.0, 0.0, 6.0, 0.0, True), (5.0, 5.0, 6.0, 0.0, True)] for _ in range(200)]
    m = compute(make_log(traj, {}))
    assert m["deadlock"] and not m["all_finished"]
    assert m["max_wait"] == pytest.approx(200 * DT)
    assert m["mutex_violations"] == pytest.approx(200 * DT)
    assert math.isnan(m["time_to_clear"])


def test_infeasible_count():
    traj = [[(0.0, 0.0, 0.0, 0.5, True), (9.0, 0.0, 0.0, 0.5, True)] for _ in range(10)]
    m = compute(make_log(traj, {0: 1.0, 1: 1.0}, cbf="INFEASIBLE_FALLBACK"))
    assert m["qp_infeasible_count"] == 20
