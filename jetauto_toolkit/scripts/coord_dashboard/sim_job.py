#!/usr/bin/env python3
"""Offline CBF + lock test for the coordination dashboard (no ROS, nothing moves).

    python3 sim_job.py --repo <CSCI-513 checkout> --scenario intersection_4 \
        --delay trace:<file> --out <dir> [--param vehicle.v_max=0.25]

Runs the scenario with every variant (full, cbf_only, cbf_no_margin, fifo_only) through
the repo's fastsim, prints a metrics line per variant and writes <out>/result.json with
the metrics, the scenario geometry and the car trajectories at 5 Hz for the viewer.
PASS = the `full` variant (lock + CBF + latency margin) has no collision, no barrier or
mutex violation, no deadlock and every car finishes. The other variants are ablations:
their failures are expected and shown for comparison only.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path


def clean(v):
    if isinstance(v, float) and (math.isnan(v) or math.isinf(v)):
        return None
    if hasattr(v, "item"):
        return clean(v.item())
    return v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", required=True)
    ap.add_argument("--scenario", required=True)
    ap.add_argument("--delay", default="const:0")
    ap.add_argument("--loss", default="none")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--param", action="append", default=[])
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    sys.path.insert(0, a.repo)
    from coord_core.config import load_params
    from fastsim.agent import VARIANTS
    from fastsim.metrics import compute
    from fastsim.run import parse_overrides
    from fastsim.scenarios import load_scenario
    from fastsim.world import run_once

    params = load_params(overrides=parse_overrides(a.param))
    sc = load_scenario(a.scenario)
    out = {"scenario": sc.name, "kind": "sim", "delay": a.delay, "loss": a.loss, "seed": a.seed,
           "params": a.param, "radius": params.vehicle.radius,
           "paths": {k: [list(map(float, xy)) for xy in p.points] for k, p in sc.paths.items()},
           "boxes": {k: list(b) for k, b in sc.boxes.items()},
           "cars": [{"id": c.id, "path": c.path} for c in sc.cars], "variants": {}}
    for v in VARIANTS:
        t0 = time.time()
        log = run_once(sc, params, variant=v, seed=a.seed, delay=a.delay, loss=a.loss)
        m = {k: clean(x) for k, x in compute(log).items() if not isinstance(x, (dict, list))}
        df = log.frame()
        every = max(1, int(round(0.2 / log.dt)))
        steps = sorted(df.t.unique())[::every]
        df = df[df.t.isin(set(steps))]
        traj = {}
        for car, g in df.groupby("car"):
            traj[int(car)] = {c: [clean(x) for x in g[c].tolist()]
                              for c in ("t", "x", "y", "v", "lock_state", "cbf", "min_h_belief",
                                        "active", "fail_safe")}
        out["variants"][v] = {"metrics": m, "traj": traj, "wall_s": round(time.time() - t0, 1)}
        print(f"{v:14s} collisions={m.get('collisions')} deadlock={m.get('deadlock')} "
              f"mutex={m.get('mutex_violations')} violations={m.get('violations')} "
              f"min_h={m.get('min_h')} time_to_clear={m.get('time_to_clear')} "
              f"max_wait={m.get('max_wait')}", flush=True)
    f = out["variants"]["full"]["metrics"]
    ok = (not f.get("collisions") and not f.get("violations") and not f.get("mutex_violations")
          and not f.get("deadlock") and f.get("all_finished", True) is not False)
    out["pass"] = bool(ok)
    Path(a.out).mkdir(parents=True, exist_ok=True)
    (Path(a.out) / "result.json").write_text(json.dumps(out))
    print("RESULT " + ("PASS" if ok else "FAIL") + ": full variant (lock + CBF + margin)", flush=True)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
