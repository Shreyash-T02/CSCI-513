"""Run one scenario and print its metrics.

    python -m fastsim.run --scenario intersection_4 --variant full \
        --delay lognormal:0.04,0.12 --loss ge:0.02,0.3 --seed 3 --plot

`--variant all` runs the four variants side by side. `--plot` saves the trajectories
and speed profiles to results/plots/.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from coord_core.config import load_params
from fastsim.agent import VARIANTS
from fastsim.metrics import compute
from fastsim.scenarios import load_scenario
from fastsim.world import RunLog, run_once

SHOWN = ("min_h", "violations", "collisions", "mutex_violations", "deadlock", "max_wait",
         "time_to_clear", "qp_infeasible_count", "fail_safe_stops", "delay_p95")


def parse_overrides(items: list[str]) -> dict:
    out = {}
    for item in items:
        key, _, val = item.partition("=")
        out[key] = json.loads(val)
    return out


def plot(logs: list[RunLog], out_dir: Path) -> Path:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, len(logs), figsize=(4.2 * len(logs), 7.5), squeeze=False)
    for col, log in enumerate(logs):
        df = log.frame()
        ax_xy, ax_v = axes[0, col], axes[1, col]
        for box in log.scenario.boxes.values():
            xmin, ymin, xmax, ymax = box
            ax_xy.add_patch(plt.Rectangle((xmin, ymin), xmax - xmin, ymax - ymin,
                                          color="0.85", zorder=0))
        for car, g in df[df.active].groupby("car"):
            ax_xy.plot(g.x, g.y, lw=1.5, label=f"car {car}")
            ax_v.plot(g.t, g.v, lw=1.2, label=f"car {car}")
        m = compute(log)
        ax_xy.set_title(f"{log.variant}\nmin_h={m['min_h']:.2f}  collisions={m['collisions']}"
                        f"  deadlock={m['deadlock']}", fontsize=9)
        ax_xy.set_aspect("equal")
        ax_v.set_xlabel("t [s]")
        ax_v.set_ylabel("v [m/s]")
    axes[0, 0].legend(fontsize=7)
    fig.suptitle(f"{logs[0].scenario.name}, seed {logs[0].seed}")
    fig.tight_layout()
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / f"{logs[0].scenario.name}_seed{logs[0].seed}.png"
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--scenario", default="intersection_4")
    ap.add_argument("--variant", default="full", choices=(*VARIANTS, "all"))
    ap.add_argument("--delay", default="const:0")
    ap.add_argument("--loss", default="none")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--async", dest="async_mode", action="store_true",
                    help="give each agent a random phase offset within the step")
    ap.add_argument("--param", action="append", default=[], metavar="KEY=VALUE",
                    help="override config, e.g. --param network.tau_max=0.3")
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--out", default="results/plots")
    args = ap.parse_args(argv)

    params = load_params(overrides=parse_overrides(args.param))
    scenario = load_scenario(args.scenario)
    variants = VARIANTS if args.variant == "all" else (args.variant,)
    logs = []
    print(f"{'variant':14s} " + " ".join(f"{k:>12s}" for k in SHOWN))
    for variant in variants:
        log = run_once(scenario, params, variant=variant, seed=args.seed, delay=args.delay,
                       loss=args.loss, async_mode=args.async_mode)
        logs.append(log)
        m = compute(log)
        print(f"{variant:14s} " + " ".join(
            f"{m[k]:12.3f}" if isinstance(m[k], float) else f"{str(m[k]):>12s}" for k in SHOWN))
    if args.plot:
        print(f"plot: {plot(logs, Path(args.out))}")


if __name__ == "__main__":
    main()
