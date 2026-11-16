"""Record the constraints that make lane CBF runs infeasible.

    python -m fastsim.investigate_cbf --scenario intersection_4 --seed 3

Only received peer views enter the controller. Trace collection wraps the agent's
filter call without changing decisions or consulting other vehicles' true state.
"""

from __future__ import annotations

import argparse
from collections import Counter
from contextlib import ExitStack
from dataclasses import asdict
import json
import math
from pathlib import Path
from unittest.mock import patch

from coord_core.agent import Agent
from coord_core.cbf.barriers import encounter_row
from coord_core.cbf_api import cbf_filter
from coord_core.config import load_params
from fastsim.metrics import compute
from fastsim.scenarios import load_scenario
from fastsim.world import run_once


def investigate(scenario, seed, delay, loss, reference_encounter=False):
    blocking, reasons = Counter(), Counter()
    samples = {}
    calls = 0
    lock_events, previous_inside = [], {}
    agent_step = Agent.step

    def traced_step(agent, t, own, inbox):
        locks = agent.lock.locks if agent.lock else {}
        before = {key: {"state": rl.state.value, "lease_until": rl.lease_until}
                  for key, rl in locks.items()}
        queue = list(agent.in_flight)
        result = agent_step(agent, t, own, inbox)
        for key, rl in locks.items():
            inside = rl.region.inside(own.path_id, own.s, agent.radius)
            after = {"state": rl.state.value, "lease_until": rl.lease_until}
            previous = previous_inside.get((agent.car_id, key), False)
            if before[key] != after or inside != previous:
                lock_events.append({"t": t, "car_id": agent.car_id, "region": key,
                                    "s": own.s, "v": own.v, "physically_inside": inside,
                                    "before": before[key], "after": after,
                                    "in_flight": queue, "issued_accel": result[0][0]})
            previous_inside[(agent.car_id, key)] = inside
        return result

    def traced(ego, peers, nominal, stop_line, params):
        nonlocal calls
        result = cbf_filter(ego, peers, nominal, stop_line, params)
        _, _, diag = result
        calls += 1
        reasons[diag["reason"]] += 1
        for row_id in diag.get("blocking", []):
            kind = row_id.rstrip("0123456789")
            blocking[kind] += 1
            # Keep one physical example per path and blocking constraint family.
            key = f"path{ego.path_id}:{kind}"
            if key not in samples or (ego.v < 1e-6 and samples[key]["ego"]["v"] >= 1e-6):
                samples[key] = {"ego": asdict(ego), "peers": [asdict(p) for p in peers],
                                "nominal": nominal,
                                "stop_line": asdict(stop_line) if stop_line else None,
                                "diagnostics": diag}
        return result

    params = load_params(overrides={"cbf.backend": "lane_qp"})
    with ExitStack() as stack:
        stack.enter_context(patch("coord_core.agent.cbf_filter", traced))
        stack.enter_context(patch.object(Agent, "step", traced_step))
        if reference_encounter:
            stack.enter_context(patch("coord_core.cbf.lane.robust_encounter_row", encounter_row))
        log = run_once(load_scenario(scenario), params, seed=seed, delay=delay, loss=loss)
    return {"scenario": scenario, "seed": seed, "delay": delay, "loss": loss,
            "encounter_model": "reference" if reference_encounter else "corrected",
            "params": asdict(params), "metrics": compute(log), "filter_calls": calls,
            "reasons": dict(reasons), "blocking_rows": dict(blocking),
            "examples": list(samples.values()), "lock_events": lock_events}


def finite(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: finite(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite(item) for item in value]
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", default="intersection_4")
    parser.add_argument("--seed", type=int, default=3)
    parser.add_argument("--delay", default="lognormal:0.1,0.3")
    parser.add_argument("--loss", default="ge:0.006,0.3")
    parser.add_argument("--reference-encounter", action="store_true",
                        help="reproduce with the original handoff encounter equation")
    parser.add_argument("--out", type=Path, default=Path("results/cbf_investigation.json"))
    args = parser.parse_args(argv)
    result = investigate(args.scenario, args.seed, args.delay, args.loss, args.reference_encounter)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(finite(result), indent=2, allow_nan=False) + "\n")
    print(json.dumps({"reasons": result["reasons"], "blocking_rows": result["blocking_rows"]}))
    print(f"Trace: {args.out}")


if __name__ == "__main__":
    main()
