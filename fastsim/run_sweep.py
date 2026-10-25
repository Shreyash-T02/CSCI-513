"""Parameter sweep: grid -> multiprocessing.Pool -> results.parquet (SCENARIO_SIM.md §A.6).

    python -m fastsim.run_sweep --name smoke            # the Stage 1 smoke grid
    python -m fastsim.run_sweep --name smoke --plot     # plus min_h / time_to_clear plots

Each grid row is a pure `run_one(config) -> metrics row`. The output directory gets
results.parquet and sweep.yaml (the exact grid and the git SHA), so any row can be
replayed with `python -m fastsim.replay results/<name> --row <id>`.
"""

from __future__ import annotations

import argparse
import itertools
import os
import subprocess
import time
from multiprocessing import Pool
from pathlib import Path

import yaml

GRIDS = {
    "smoke": {
        "scenario": ["intersection_4", "intersection_N"],
        "variant": ["full", "cbf_only", "cbf_no_margin", "fifo_only"],
        "delay": ["lognormal:0.02,0.06", "lognormal:0.1,0.3", "lognormal:0.3,0.8"],
        "loss": ["none", "ge:0.006,0.3"],
        "seed": list(range(10)),
    },
}


def expand(grid: dict) -> list[dict]:
    keys = list(grid)
    rows = [dict(zip(keys, combo)) for combo in itertools.product(*(grid[k] for k in keys))]
    for i, row in enumerate(rows):
        row["row"] = i
    return rows


def run_one(config: dict) -> dict:
    """Pure: one config in, one metrics row out. No shared state."""
    from coord_core.config import load_params
    from fastsim.metrics import compute
    from fastsim.scenarios import load_scenario
    from fastsim.world import run_once

    params = load_params(overrides=config.get("params"))
    log = run_once(load_scenario(config["scenario"]), params, variant=config["variant"],
                   seed=config["seed"], delay=config["delay"], loss=config["loss"],
                   async_mode=config.get("async", False))
    return {**{k: v for k, v in config.items() if k != "params"}, **compute(log)}


def git_sha() -> str:
    try:
        return subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True,
                              check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def delay_p95(spec: str) -> float:
    kind, _, args = spec.partition(":")
    nums = [float(x) for x in args.split(",")] if args else [0.0]
    return nums[-1] if kind in ("lognormal", "uniform", "const") else float("nan")


def plot(df, out_dir: Path) -> list[Path]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    df = df.assign(delay_p95_spec=df["delay"].map(delay_p95))
    paths = []
    for metric, label in (("min_h", "min_h [m] (true gap - d_min)"),
                          ("time_to_clear", "time to clear [s]")):
        scenarios = sorted(df.scenario.unique())
        fig, axes = plt.subplots(1, len(scenarios), figsize=(5.5 * len(scenarios), 4),
                                 squeeze=False)
        for ax, scen in zip(axes[0], scenarios):
            sub = df[df.scenario == scen]
            for variant, g in sub.groupby("variant"):
                stats = g.groupby("delay_p95_spec")[metric].agg(["mean", "min", "max"])
                ax.plot(stats.index, stats["mean"], marker="o", label=variant)
                ax.fill_between(stats.index, stats["min"], stats["max"], alpha=0.15)
            if metric == "min_h":
                ax.axhline(0.0, color="k", lw=0.8, ls="--")
            ax.set_title(scen)
            ax.set_xlabel("delay p95 [s]")
            ax.set_ylabel(label)
        axes[0, 0].legend(fontsize=8)
        fig.tight_layout()
        path = out_dir / f"{metric}_vs_delay.png"
        fig.savefig(path, dpi=120)
        plt.close(fig)
        paths.append(path)
    return paths


def main(argv: list[str] | None = None) -> None:
    import pandas as pd

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--name", default="smoke", choices=sorted(GRIDS))
    ap.add_argument("--out", default="results")
    ap.add_argument("--workers", type=int, default=max((os.cpu_count() or 2) - 1, 1))
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args(argv)

    grid = GRIDS[args.name]
    rows = expand(grid)
    out_dir = Path(args.out) / args.name
    out_dir.mkdir(parents=True, exist_ok=True)
    with open(out_dir / "sweep.yaml", "w") as f:
        yaml.safe_dump({"name": args.name, "git_sha": git_sha(), "grid": grid,
                        "rows": len(rows)}, f, sort_keys=False)

    t0 = time.time()
    with Pool(args.workers) as pool:
        results = []
        for k, res in enumerate(pool.imap_unordered(run_one, rows), 1):
            results.append(res)
            if k % 50 == 0 or k == len(rows):
                print(f"{k}/{len(rows)} runs, {time.time() - t0:.0f}s", flush=True)
    df = pd.DataFrame(results).sort_values("row").reset_index(drop=True)
    df.to_parquet(out_dir / "results.parquet")
    print(f"wrote {out_dir / 'results.parquet'}")

    summary = df.groupby(["scenario", "variant", "delay"]).agg(
        collisions=("collisions", "sum"), viol_runs=("violations", lambda v: int((v > 0).sum())),
        deadlocks=("deadlock", "sum"), min_h=("min_h", "min"),
        clear_s=("time_to_clear", "mean"), fail_safe=("fail_safe_stops", "sum"))
    print(summary.to_string())
    if args.plot:
        for p in plot(df, out_dir):
            print(f"plot: {p}")


if __name__ == "__main__":
    main()
