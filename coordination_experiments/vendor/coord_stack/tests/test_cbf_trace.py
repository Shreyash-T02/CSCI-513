"""The investigation wrapper must observe the simulator without changing it."""

from dataclasses import replace

from coord_core.config import load_params
from fastsim.investigate_cbf import finite, investigate
from fastsim.metrics import compute
from fastsim.scenarios import load_scenario
from fastsim.world import run_once


def test_constraint_tracing_does_not_change_run(monkeypatch):
    scenario = replace(load_scenario("intersection_4"), duration=1.)
    params = load_params(overrides={"cbf.backend": "lane_qp"})
    expected = compute(run_once(scenario, params, seed=3, delay="const:0.1", loss="none"))
    monkeypatch.setattr("fastsim.investigate_cbf.load_scenario", lambda _: scenario)
    report = investigate("intersection_4", 3, "const:0.1", "none")
    assert finite(report["metrics"]) == finite(expected)
    assert report["filter_calls"] > 0
