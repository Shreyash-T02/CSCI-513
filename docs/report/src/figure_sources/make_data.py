"""Tables behind the pgfplots figures and the numbers quoted in the report.

Usage: python make_data.py <results dir> <data dir>
  <results dir> holds degradation/, tau_max/, loss/, measured_net/ and blackout/ as written by
  `python -m fastsim.run_sweep --name <sweep> --out <results dir>`.
Writes data/*.dat and prints every number the text of Section 6 quotes.
"""
import re, sys
from pathlib import Path
import numpy as np, pandas as pd

R, OUT = Path(sys.argv[1]), Path(sys.argv[2])
pd.set_option("display.width", 220)
COLS = {"cbf_no_margin": "cbfnomargin", "cbf_only": "cbfonly", "fifo_only": "fifoonly", "full": "full"}


def load(name):
    d = pd.read_parquet(R / name / "results.parquet")
    d["unsafe"] = (d.violations > 0) | (d.collisions > 0)
    d["coll"] = d.collisions > 0
    d["mutex"] = d.mutex_violations > 0
    d["p95"] = d.delay.map(lambda s: float(s.rsplit(",", 1)[1]) if s.startswith("lognormal") else np.nan)
    return d


def write(name, frame):
    frame.to_csv(OUT / name, sep=" ", index=False, na_rep="nan")


d = load("degradation")
print("== degradation, per variant")
print(d.groupby("variant").agg(n=("seed", "size"), coll=("coll", "sum"), unsafe=("unsafe", "sum"),
                               dead=("deadlock", "sum"), min_h=("min_h", "min"),
                               finished=("all_finished", "sum")))
print("full: mutex-violating runs", int(d[d.variant == "full"].mutex.sum()))
print(d[d.unsafe].groupby(["variant", "scenario"]).size())
print(d[d.deadlock].groupby(["variant", "scenario"]).size())
iN = d[d.scenario == "intersection_N"]
write("unsafe_iN.dat", (iN.pivot_table(index="p95", columns="variant", values="unsafe") * 100)
      .rename(columns=COLS).reset_index())
write("dead_all.dat", (d.pivot_table(index="p95", columns="variant", values="deadlock") * 100)
      .rename(columns=COLS).reset_index())
f = iN[iN.variant == "full"].groupby("p95")
ttc = pd.DataFrame({"med": f.time_to_clear.median(), "q1": f.time_to_clear.quantile(0.25),
                    "q3": f.time_to_clear.quantile(0.75), "fs": f.fail_safe_stops.mean()}).reset_index()
write("ttc_full.dat", ttc)
print(ttc.round(2))
print("fallback steps per run, full, all scenarios:",
      d[d.variant == "full"].groupby("p95").qp_infeasible_count.mean().round(1).to_dict())
print("fallback steps per run, full, intersection_N:", f.qp_infeasible_count.mean().round(1).to_dict())
c = d[(d.variant == "cbf_only") & (d.scenario == "corridor_2")]
print("cbf_only corridor: unsafe", int(c.unsafe.sum()), "of", len(c), "worst h", round(c.min_h.min(), 4))
print("full min h per scenario:", d[d.variant == "full"].groupby("scenario").min_h.min().round(4).to_dict())

if (R / "tau_max").exists():
    t = load("tau_max"); key = "p_network.tau_max"
    names = {0.25: "t025", 0.5: "t050", 0.75: "t075", 1.0: "t100"}
    write("taumax_ttc.dat", t.pivot_table(index="p95", columns=key, values="time_to_clear",
                                          aggfunc="median", dropna=False).rename(columns=names).reset_index())
    write("taumax_dead.dat", (t.pivot_table(index="p95", columns=key, values="deadlock") * 100)
          .rename(columns=names).reset_index())
    print("== tau_max: unsafe runs", int(t.unsafe.sum()))
    print(t.groupby([key, "p95"]).agg(dead=("deadlock", "mean"), ttc=("time_to_clear", "median"),
                                      fs=("fail_safe_stops", "mean")).round(2).unstack(0))
if (R / "loss").exists():
    l = load("loss"); l = l[l.scenario == "intersection_N"]
    l["p"] = l.loss.map(lambda s: 0.0 if s == "none" else float(s.split(":")[1]) if s.startswith("bernoulli") else np.nan)
    b = l.dropna(subset=["p"])
    write("loss_unsafe.dat", (b.pivot_table(index="p", columns="variant", values="unsafe") * 100)
          .rename(columns=COLS).reset_index())
    write("loss_ttc.dat", b[b.variant == "full"].groupby("p").time_to_clear.median().reset_index())
    print("== loss, intersection_N")
    print(l.groupby(["variant", "loss"]).agg(unsafe=("unsafe", "mean"), dead=("deadlock", "mean"),
                                             ttc=("time_to_clear", "median")).round(3))
    la = load("loss"); print("full, both scenarios: unsafe", int(la[la.variant == "full"].unsafe.sum()),
                             "deadlock", int(la[la.variant == "full"].deadlock.sum()))
if (R / "measured_net").exists():
    m = load("measured_net")
    print("== measured_net")
    print(m.groupby(["variant", "scenario"]).agg(unsafe=("unsafe", "mean"), dead=("deadlock", "mean"),
                                                 ttc=("time_to_clear", "median"),
                                                 fs=("fail_safe_stops", "mean")).round(2))
if (R / "blackout").exists():
    b = load("blackout")
    b["t0"] = b.loss.map(lambda s: float(re.search(r"outage:([\d.]+),", s).group(1)))
    b["dur"] = b.loss.map(lambda s: s.rsplit(",", 1)[1])
    print("== blackout")
    print(b.groupby("scenario").agg(n=("seed", "size"), unsafe=("unsafe", "sum"), coll=("coll", "sum"),
                                    mutex=("mutex", "sum"), min_h=("min_h", "min")))
    print(b.pivot_table(index="scenario", columns="dur", values="unsafe", aggfunc="sum"))
    print(b.pivot_table(index="scenario", columns="dur", values="deadlock", aggfunc="sum"))
    print(b.pivot_table(index="scenario", columns="dur", values="all_finished", aggfunc="sum"))
    print(b[b.scenario == "intersection_N"].pivot_table(index="t0", columns="dur", values="unsafe", aggfunc="sum"))
