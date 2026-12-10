#!/usr/bin/env python3
"""Is the lock fair to the real robot? Who enters the conflict box first, over many runs.

Each run plays a scenario with car 0 as a modelled real JetAuto (dead time, acceleration, hand
placement error, SLAM pose noise; the same ScenarioRun robot path as a hardware test) and records
which car gets INSIDE first. Two settings:
  old: seed 0 every run, cars in lockstep (what the dashboard did before Nov 28)
  new: a fresh seed per run, async clock offsets (tests.seed: null, tests.async_mode: true)
For a fair lock every car should be first about 1/n of the time. Prints, per scenario and setting,
each car's share with a 95% confidence interval and a chi-square test against "all equally likely".
Settings: `fairness` in twin_dashboard.yaml.
  python3 fairness_check.py                       all scenarios in fairness.scenarios
  python3 fairness_check.py floor_intersection_4  one scenario
  python3 fairness_check.py -n 50 ...             50 runs instead of fairness.trials
"""
import csv
import math
import os
import random
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from geometry import compose  # noqa: E402
from scenario_run import ScenarioRun  # noqa: E402

CFG = yaml.safe_load(open(HERE / "twin_dashboard.yaml"))
F, T = CFG["fairness"], CFG["tests"]


def repo():
    for c in (os.environ.get("COORD_REPO"), HERE.parents[2], HERE.parents[1] / "CSCI-513-hil", HERE.parents[1] / "CSCI-513"):
        if c and (Path(c) / "coord_core").is_dir() and (Path(c) / "fastsim").is_dir():
            return Path(c)
    sys.exit("CSCI-513 code (coord_core, fastsim) not found")


def scenario_file(name):
    p = HERE.parent / "coord_dashboard" / "scenarios" / f"{name}.yaml"
    return p if p.exists() else next(repo().rglob(f"fastsim/scenarios/{name}.yaml"))


class RobotModel:
    """The JetAuto as hw sees it: body-frame twist in, delayed and acceleration-limited, pose out."""

    def __init__(self, start, rng, dt):
        sp, yw = F["placement_sigma_m"], math.radians(F["placement_yaw_deg"])
        x, y, th = start
        ax, ay = rng.gauss(0, sp), rng.gauss(0, sp)
        self.pose = [x + ax * math.cos(th) - ay * math.sin(th), y + ax * math.sin(th) + ay * math.cos(th),
                     th + rng.gauss(0, yw)]
        self.v = [0.0, 0.0, 0.0]
        self.q = deque([(0.0, 0.0, 0.0)] * max(1, int(round(F["dead_time_s"] / dt))))
        self.rng, self.dt = rng, dt

    def measured(self):
        n = F["pose_noise_m"]
        return (self.pose[0] + self.rng.gauss(0, n), self.pose[1] + self.rng.gauss(0, n), self.pose[2])

    def step(self, twist):
        self.q.append(twist or (0.0, 0.0, 0.0))
        cmd = self.q.popleft()
        a = F["accel"] * self.dt
        self.v = [v + max(-a, min(a, c - v)) for v, c in zip(self.v, cmd)]
        x, y, th = self.pose
        self.pose = list(compose((x, y, th), (self.v[0] * self.dt, self.v[1] * self.dt, self.v[2] * self.dt)))


def first_in_box(name, seed, async_mode, rng):
    caps = {"v": T["v_max"], "lateral": T["max_lateral"], "yaw_rate": T["max_yaw_rate"]}
    d = T["delay"]
    delay = f"trace:{repo() / d[6:]}" if d.startswith("trace:") else d
    run = ScenarioRun(repo(), str(scenario_file(name)), "full", delay, "none", seed,
                      {"vehicle.v_max": float(T["v_max"])}, robot_car0=True, caps=caps, async_mode=async_mode)
    robot = RobotModel(run.start0, rng, run.dt)
    t = 0.0
    while not run.done and t < F["max_sim_s"]:
        cars, twist = run.step(robot.measured(), t)
        inside = [c["id"] for c in cars if c["lock"] == "INSIDE"]
        if inside:
            return inside[0]
        robot.step(twist)
        t += run.dt
    return None


def wilson(k, n, z=1.96):
    if n == 0:
        return (0.0, 0.0)
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return (max(0.0, c - h), min(1.0, c + h))


def chi2_p(counts):
    """p-value of a chi-square goodness-of-fit test against equal shares (df = n - 1)."""
    n, k = sum(counts), len(counts)
    if n == 0 or k < 2:
        return float("nan")
    e = n / k
    x = sum((c - e) ** 2 / e for c in counts)
    df = k - 1                                  # regularised upper gamma Q(df/2, x/2), series form
    a, z = df / 2.0, x / 2.0
    if z == 0:
        return 1.0
    term = s = 1.0 / a
    for i in range(1, 500):
        term *= z / (a + i)
        s += term
        if term < 1e-12 * s:
            break
    lower = math.exp(-z + a * math.log(z) - math.lgamma(a)) * s
    return max(0.0, min(1.0, 1.0 - lower))


def main():
    args = sys.argv[1:]
    if args[:1] == ["-n"]:
        F["trials"], args = int(args[1]), args[2:]
    names = args or F["scenarios"]
    out = HERE.parents[2] / "jetauto_recordings" / "fairness" / datetime.now().strftime("%Y%m%d_%H%M%S")
    if not (HERE.parents[2] / "coord_core").is_dir():
        out = HERE.parents[1] / "CSCI-513" / "jetauto_recordings" / "fairness" / datetime.now().strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    rows, md = [], ["# Who enters the box first (car 0 = the real robot)", "",
                    f"{F['trials']} runs per line; robot model: dead time {F['dead_time_s']} s, accel {F['accel']} m/s^2, "
                    f"placement sigma {F['placement_sigma_m']} m / {F['placement_yaw_deg']} deg, pose noise {F['pose_noise_m']} m.", "",
                    "| scenario | setting | cars | first into the box: share (95% CI) | robot first | chi-square p (fair if > 0.05) |",
                    "|---|---|---|---|---|---|"]
    print(f"{F['trials']} runs per line. Results: {out}")
    for name in names:
        n_cars = len(yaml.safe_load(open(scenario_file(name)))["cars"])
        for setting, async_mode in (("old (seed 0, lockstep)", False), ("new (random seed, async)", True)):
            counts, t0 = [0] * n_cars, time.time()
            rng = random.Random(1)
            for k in range(F["trials"]):
                seed = 0 if not async_mode else rng.getrandbits(32)
                first = first_in_box(name, seed, async_mode, rng)
                rows.append({"scenario": name, "setting": setting, "trial": k, "seed": seed, "first": first})
                if first is not None:
                    counts[first] += 1
            n = sum(counts)
            shares = " / ".join(f"car {i}: {c / n:.0%} ({wilson(c, n)[0]:.0%}-{wilson(c, n)[1]:.0%})" for i, c in enumerate(counts)) if n else "nobody entered"
            p = chi2_p(counts)
            line = f"| {name} | {setting} | {n_cars} | {shares} | {counts[0]}/{n} | {p:.3g} |"
            md.append(line)
            print(f"{name:22s} {setting:26s} robot first {counts[0]:3d}/{n:<3d}  {shares}  chi2 p={p:.3g}  ({time.time() - t0:.0f} s)", flush=True)
    with open(out / "runs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["scenario", "setting", "trial", "seed", "first"])
        w.writeheader(); w.writerows(rows)
    (out / "summary.md").write_text("\n".join(md) + "\n")
    print(f"saved {out / 'summary.md'} and runs.csv")


if __name__ == "__main__":
    main()
