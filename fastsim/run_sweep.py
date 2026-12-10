"""Parameter sweep: grid -> multiprocessing.Pool -> results.parquet (SCENARIO_SIM.md §A.6).

    python -m fastsim.run_sweep --name smoke            # the Stage 1 smoke grid
    python -m fastsim.run_sweep --name smoke --plot     # plus min_h / time_to_clear plots

Each grid row is a pure `run_one(config) -> metrics row`. The output directory gets
results.parquet, sweep.yaml (the exact grid and the git SHA) and a params.yaml
snapshot, so any row can be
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

VARIANTS = ["full", "cbf_only", "cbf_no_margin", "fifo_only"]
SCENARIOS = ["intersection_4", "intersection_N", "merge_2", "corridor_2"]
# Delay p95 from well below to twice tau_max (0.5 s); p50 = p95 / 3 (Wi-Fi-like tail).
DELAYS = [f"lognormal:{p95 / 3:.3f},{p95}" for p95 in (0.06, 0.15, 0.3, 0.45, 0.6, 0.8, 1.0)]

GRIDS = {
    "smoke": {
        "scenario": ["intersection_4", "intersection_N"],
        "variant": VARIANTS,
        "delay": ["lognormal:0.02,0.06", "lognormal:0.1,0.3", "lognormal:0.3,0.8"],
        "loss": ["none", "ge:0.006,0.3"],
        "seed": list(range(10)),
    },
    # Stage 2 main result: safety and throughput versus latency, every variant.
    "degradation": {
        "scenario": SCENARIOS,
        "variant": VARIANTS,
        "delay": DELAYS,
        "loss": ["none", "ge:0.006,0.3"],
        "seed": list(range(10)),
    },
    # The UNKNOWN cutoff trades throughput for safety: sweep it against latency.
    "tau_max": {
        "scenario": ["intersection_N"],
        "variant": ["full"],
        "params": [{"network.tau_max": v} for v in (0.25, 0.5, 0.75, 1.0)],
        "delay": DELAYS,
        "loss": ["ge:0.006,0.3"],
        "seed": list(range(10)),
    },
    # Loss at a fixed, moderate delay: independent and bursty (Gilbert-Elliott).
    "loss": {
        "scenario": ["intersection_4", "intersection_N"],
        "variant": ["full", "cbf_no_margin", "fifo_only"],
        "delay": ["lognormal:0.05,0.15"],
        "loss": ["none", "bernoulli:0.05", "bernoulli:0.1", "bernoulli:0.2", "bernoulli:0.3",
                 "bernoulli:0.5", "ge:0.01,0.3", "ge:0.05,0.3", "ge:0.1,0.3"],
        "seed": list(range(10)),
    },
}

# Nirmal's Nov 8 Wi-Fi measurement (2400 pings, RTT used as car-to-car one-way delay).
WIFI_TRACE = "config/traces/wifi_jetauto_20261108.txt"
GRIDS["measured_net"] = {
    "scenario": SCENARIOS,
    "variant": VARIANTS,
    "delay": [f"trace:{WIFI_TRACE}"],
    "loss": ["none", "ge:0.006,0.3"],
    "seed": list(range(10)),
}

# Total radio silence: every message sent in [t0, t0 + dur) is lost on every link. The
# start times cover the queue approaching, braking for and waiting at the stop lines.
GRIDS["blackout"] = {
    "scenario": SCENARIOS,
    "variant": ["full"],
    "delay": ["lognormal:0.05,0.15"],
    "loss": [f"none+outage:{t0},{dur}" for t0 in (6.0, 8.0, 9.5, 11.0, 14.0, 20.0)
             for dur in (1.0, 2.0, 3.0, 5.0, "inf")],
    "seed": list(range(10)),
}

# How each grid is plotted: x axis, line colour, and one panel per facet value.
PLOTS = {
    "smoke": ("delay_p95", "variant"),
    "degradation": ("delay_p95", "variant"),
    "tau_max": ("delay_p95", "p_network.tau_max"),
    "loss": ("loss_rate", "variant"),
    "measured_net": ("loss_rate", "variant"),
    "blackout": ("loss_rate", "variant"),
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

    overrides = config.get("params") or {}
    params = load_params(overrides=overrides)
    log = run_once(load_scenario(config["scenario"]), params, variant=config["variant"],
                   seed=config["seed"], delay=config["delay"], loss=config["loss"],
                   async_mode=config.get("async", False))
    return {**{k: v for k, v in config.items() if k != "params"},
            **{f"p_{k}": v for k, v in overrides.items()}, **compute(log)}


def git_sha() -> str:
    try:
        return subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True,
                              check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def delay_p95(spec: str) -> float:
    kind, _, args = spec.partition(":")
    if kind == "trace":
        import numpy as np
        return float(np.percentile([float(x) for x in Path(args).read_text().split()], 95))
    nums = [float(x) for x in args.split(",")] if args else [0.0]
    return nums[-1] if kind in ("lognormal", "uniform", "const") else float("nan")


def loss_rate(spec: str) -> float:
    """Stationary loss probability of a loss spec (Gilbert-Elliott: p / (p + r))."""
    kind, _, args = spec.partition("+outage:")[0].partition(":")
    nums = [float(x) for x in args.split(",")] if args else []
    if kind == "none":
        return 0.0
    if kind == "bernoulli":
        return nums[0]
    if kind == "ge":
        p, r = nums[0], nums[1]
        good, bad = (nums[2], nums[3]) if len(nums) == 4 else (0.0, 1.0)
        return (r * good + p * bad) / (p + r)
    return float("nan")


def _mean_ci(x):
    """Mean and 95% normal-approximation half-width over seeds."""
    import numpy as np
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    if len(x) == 0:
        return float("nan"), float("nan")
    return float(x.mean()), float(1.96 * x.std(ddof=1) / np.sqrt(len(x))) if len(x) > 1 else 0.0


def _rate_ci(hits):
    """Event rate and its 95% Wilson interval (lo, hi)."""
    import numpy as np
    hits = np.asarray(hits, dtype=bool)
    n, k, z = len(hits), int(hits.sum()), 1.96
    if n == 0:
        return float("nan"), float("nan"), float("nan")
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return p, max(c - h, 0.0), min(c + h, 1.0)


# (column, y label, kind): "rate" plots the share of runs where the column is > 0.
PLOT_METRICS = (
    ("unsafe", "runs with a collision or barrier violation [%]", "rate"),
    ("deadlock", "runs that deadlocked [%]", "rate"),
    ("min_h", "min_h [m] (true gap - d_min)", "mean"),
    ("time_to_clear", "time to clear [s]", "mean"),
    ("fail_safe_stops", "fail-safe stops per run", "mean"),
)


def plot(df, out_dir: Path, x: str = "delay_p95", hue: str = "variant",
         tau_max: float | None = None) -> list[Path]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    df = df.assign(delay_p95=df["delay"].map(delay_p95), loss_rate=df["loss"].map(loss_rate),
                   unsafe=(df["collisions"] > 0) | (df["violations"] > 0))
    xlabel = {"delay_p95": "delay p95 [s]", "loss_rate": "stationary loss rate"}.get(x, x)
    paths = []
    for metric, label, kind in PLOT_METRICS:
        scenarios = sorted(df.scenario.unique())
        fig, axes = plt.subplots(1, len(scenarios), figsize=(4.6 * len(scenarios), 3.8),
                                 squeeze=False, sharey=kind == "rate")
        for ax, scen in zip(axes[0], scenarios):
            sub = df[df.scenario == scen]
            for key, g in sub.groupby(hue):
                xs, ys, lo, hi = [], [], [], []
                for xv, gg in sorted(g.groupby(x), key=lambda kv: kv[0]):
                    if kind == "rate":
                        p, a, b = _rate_ci(gg[metric] > 0)
                        xs.append(xv); ys.append(100 * p); lo.append(100 * a); hi.append(100 * b)
                    else:
                        m, h = _mean_ci(gg[metric])
                        xs.append(xv); ys.append(m); lo.append(m - h); hi.append(m + h)
                name = f"{hue.removeprefix('p_network.')}={key}" if hue != "variant" else key
                ax.plot(xs, ys, marker="o", ms=3, label=name)
                ax.fill_between(xs, lo, hi, alpha=0.15)
            if metric == "min_h":
                ax.axhline(0.0, color="k", lw=0.8, ls="--")
            if tau_max is not None and x == "delay_p95":
                ax.axvline(tau_max, color="grey", lw=0.8, ls=":")
            ax.set_title(scen)
            ax.set_xlabel(xlabel)
            ax.set_ylabel(label)
        axes[0, 0].legend(fontsize=7)
        fig.tight_layout()
        path = out_dir / f"{metric}_vs_{x.split('_')[0]}.png"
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
    # Snapshot the parameters so a replay later uses exactly these values.
    from coord_core.config import DEFAULT_PATH
    (out_dir / "params.yaml").write_text(DEFAULT_PATH.read_text(encoding="utf-8"), encoding="utf-8")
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
        from coord_core.config import load_params
        x, hue = PLOTS.get(args.name, ("delay_p95", "variant"))
        for p in plot(df, out_dir, x=x, hue=hue, tau_max=load_params().network.tau_max):
            print(f"plot: {p}")


if __name__ == "__main__":
    main()
