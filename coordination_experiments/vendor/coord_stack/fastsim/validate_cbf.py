"""Compare CBF backends and write a readiness report, including liveness failures.

    python -m fastsim.validate_cbf --seeds 0 1 2 --out results/cbf_integration.json

Exit 1 means at least one backend failed a safety or completion gate. This is
an integration check on the path simulator, not a hardware safety certificate.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from coord_core.config import load_params
from fastsim.metrics import compute
from fastsim.scenarios import load_scenario
from fastsim.world import run_once

SCENARIOS = ("intersection_4", "intersection_N", "corridor_2", "merge_2")
PROFILES = {"clean": ("const:0", "none"),
            "delayed": ("lognormal:0.1,0.3", "ge:0.006,0.3")}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    parser.add_argument("--out", type=Path, default=Path("results/cbf_integration.json"))
    args = parser.parse_args(argv)
    rows, summary = [], {}
    for backend in ("legacy", "lane_qp"):
        params = load_params(overrides={"cbf.backend": backend})
        for scenario in SCENARIOS:
            for profile, (delay, loss) in PROFILES.items():
                for seed in args.seeds:
                    metrics = compute(run_once(load_scenario(scenario), params, seed=seed,
                                               delay=delay, loss=loss))
                    safe = (metrics["collisions"] == metrics["violations"] == 0
                            and metrics["mutex_violations"] == 0)
                    complete = metrics["all_finished"] and not metrics["deadlock"]
                    rows.append({"backend": backend, "profile": profile,
                                 "safety_pass": safe, "completion_pass": complete, **metrics})
        cases = [row for row in rows if row["backend"] == backend]
        summary[backend] = {
            "runs": len(cases), "safety_failures": sum(not r["safety_pass"] for r in cases),
            "completion_failures": sum(not r["completion_pass"] for r in cases),
            "fallback_ticks": sum(r["qp_infeasible_count"] for r in cases),
            "ready_for_ros_validation": all(r["safety_pass"] and r["completion_pass"] for r in cases)}
        print(backend, json.dumps(summary[backend]), flush=True)

    def finite(value):
        if isinstance(value, float) and not math.isfinite(value):
            return None
        if isinstance(value, dict):
            return {key: finite(item) for key, item in value.items()}
        if isinstance(value, list):
            return [finite(item) for item in value]
        return value

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(finite({"summary": summary, "runs": rows}), indent=2) + "\n")
    print(f"Report: {args.out}")
    return 0 if all(item["ready_for_ros_validation"] for item in summary.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
