"""M2 acceptance evidence (PLAN_STAGE1 T10), each case over 20 seeds.

Tuned scenario, written down as the plan asks: `cbf_no_margin` never violates on
intersection_4 at any delay we tried (up to p95 = 0.8 s). The lock admits one car to
the box at a time, so there is no close, dynamic interaction for stale peer data to
spoil. The margin r(τ) matters when cars follow each other while the leader brakes,
which is what intersection_N's queues produce, so that case runs on intersection_N.
"""

import pytest

from coord_core.config import load_params
from fastsim.metrics import compute
from fastsim.scenarios import load_scenario
from fastsim.world import run_once

pytestmark = pytest.mark.slow

P = load_params()
SEEDS = range(20)
TAU_MAX = P.network.tau_max
DELAY_OK = f"lognormal:0.1,{0.6 * TAU_MAX:.2f}"         # p95 = 0.6 tau_max
DELAY_HIGH = f"lognormal:0.3,{1.6 * TAU_MAX:.2f}"       # p95 > tau_max
GE_2PCT = "ge:0.006,0.3"                               # stationary loss 0.006/0.306 ~ 2 %


def runs(scenario, variant, delay="const:0", loss="none"):
    scen = load_scenario(scenario)
    return [compute(run_once(scen, P, variant=variant, seed=s, delay=delay, loss=loss))
            for s in SEEDS]


def assert_clean(ms):
    for m in ms:
        assert m["collisions"] == 0, m
        assert not m["deadlock"], m
        assert m["mutex_violations"] == 0.0, m


def test_cbf_only_deadlocks_at_symmetric_intersection():
    ms = runs("intersection_4", "cbf_only")
    assert sum(m["deadlock"] for m in ms) >= 0.9 * len(ms)
    assert all(m["collisions"] == 0 for m in ms)


def test_full_no_delay_is_clean():
    ms = runs("intersection_4", "full")
    assert_clean(ms)
    assert all(m["violations"] == 0 for m in ms)


def test_full_with_delay_and_loss_is_clean():
    ms = runs("intersection_4", "full", DELAY_OK, GE_2PCT)
    assert_clean(ms)


def test_cbf_no_margin_violates_barrier_under_delay():
    ms = runs("intersection_N", "cbf_no_margin", DELAY_OK, GE_2PCT)
    assert any(m["violations"] > 0 for m in ms)


def test_full_keeps_barrier_in_queues_under_same_delay():
    ms = runs("intersection_N", "full", DELAY_OK, GE_2PCT)
    assert_clean(ms)
    assert all(m["violations"] == 0 for m in ms)


def test_full_degrades_gracefully_past_tau_max():
    ms = runs("intersection_4", "full", DELAY_HIGH, GE_2PCT)
    assert all(m["collisions"] == 0 for m in ms)
    assert sum(m["fail_safe_stops"] for m in ms) > 0


@pytest.mark.parametrize("scenario", ["corridor_2", "merge_2"])
def test_full_other_scenarios_are_clean(scenario):
    assert_clean(runs(scenario, "full", DELAY_OK, GE_2PCT))


@pytest.mark.parametrize("outage", ["3.0", "inf"])
def test_queue_stays_safe_through_a_radio_blackout(outage):
    """Leaders brake for the line while every message is lost. Followers must not run
    into them (before the tau_max cap on dead reckoning, they did)."""
    from coord_core.config import load_params
    from fastsim.metrics import compute
    from fastsim.scenarios import load_scenario
    from fastsim.world import run_once
    m = compute(run_once(load_scenario("intersection_N"), load_params(), variant="full",
                         seed=0, delay="const:0.02", loss=f"none+outage:9.5,{outage}"))
    assert m["violations"] == 0 and m["collisions"] == 0 and m["mutex_violations"] == 0
    assert m["all_finished"] == (outage != "inf")
