"""Replay one sweep row: rerun it bit for bit, save the trajectory log and a plot.

    python -m fastsim.replay results/smoke --row 17
"""

from __future__ import annotations

import argparse
from pathlib import Path

import pandas as pd

from coord_core.config import load_params
from fastsim.metrics import compute
from fastsim.run import plot
from fastsim.scenarios import load_scenario
from fastsim.world import run_once


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("sweep_dir")
    ap.add_argument("--row", type=int, required=True)
    args = ap.parse_args(argv)

    sweep = Path(args.sweep_dir)
    df = pd.read_parquet(sweep / "results.parquet")
    row = df[df["row"] == args.row].iloc[0]
    # The sweep's own params.yaml snapshot (if it has one) plus this row's overrides.
    snapshot = sweep / "params.yaml"
    overrides = {k[2:]: row[k].item() if hasattr(row[k], "item") else row[k]
                 for k in row.index if k.startswith("p_") and pd.notna(row[k])}
    params = load_params(snapshot if snapshot.exists() else None, overrides=overrides)
    log = run_once(load_scenario(row.scenario), params, variant=row.variant,
                   seed=int(row.seed), delay=row.delay, loss=row.loss)
    m = compute(log)
    for key in ("min_h", "collisions", "deadlock", "time_to_clear"):
        same = (m[key] == row[key]) or (pd.isna(m[key]) and pd.isna(row[key]))
        print(f"{key:15s} sweep={row[key]!s:>10}  replay={m[key]!s:>10}  {'ok' if same else 'DIFF'}")
    out = sweep / "replays"
    out.mkdir(exist_ok=True)
    log.frame().to_csv(out / f"row{args.row}.csv", index=False)
    print(f"log:  {out / f'row{args.row}.csv'}")
    print(f"plot: {plot([log], out)}")


if __name__ == "__main__":
    main()
