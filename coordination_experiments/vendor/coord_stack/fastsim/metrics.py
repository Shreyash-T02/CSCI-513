"""Run metrics, all from the ground-truth log and never from agent beliefs (SCENARIO_SIM.md §A.5).

Safety:     min_h, violations, collisions, mutex_violations
Liveness:   deadlock, max_wait, all_finished
Throughput: time_to_clear, mean_speed, cars_per_minute
Diagnostics: qp_infeasible_count, fail_safe_stops, message counts, realized delay p50/p95
"""

from __future__ import annotations

import math
from itertools import combinations

import numpy as np

EPS_V = 0.02          # m/s; "not moving"
T_DEADLOCK = 5.0      # s with nobody moving while someone is unfinished


def _grid(log, column: str) -> np.ndarray:
    """Reshape a per-(step, car) column into a [steps, cars] array."""
    n_cars = len(log.scenario.cars)
    return np.asarray(log.rows[column]).reshape(-1, n_cars)


def _episodes(mask: np.ndarray) -> int:
    """Number of False->True transitions along axis 0 (counting a True start)."""
    m = mask.astype(int).reshape(len(mask), -1)
    padded = np.concatenate([np.zeros((1, m.shape[1]), int), m], axis=0)
    return int(np.sum(np.diff(padded, axis=0) == 1))


def _longest_run(mask: np.ndarray) -> int:
    best = cur = 0
    for v in mask:
        cur = cur + 1 if v else 0
        best = max(best, cur)
    return best


def compute(log) -> dict:
    p = log.params
    dt = log.dt
    x, y = _grid(log, "x"), _grid(log, "y")
    s, v = _grid(log, "s"), _grid(log, "v")
    active = _grid(log, "active").astype(bool)
    paths = _grid(log, "path")[0]
    n_steps, n_cars = x.shape
    r = p.vehicle.radius
    touch = 2 * r

    min_h = math.inf
    violations = collisions = 0
    for i, j in combinations(range(n_cars), 2):
        both = active[:, i] & active[:, j]
        if not both.any():
            continue
        dist = np.hypot(x[:, i] - x[:, j], y[:, i] - y[:, j])
        h = np.where(both, dist - touch - p.cbf.d_min, np.inf)
        min_h = min(min_h, float(h.min()))
        violations += _episodes(h < 0)
        collisions += _episodes(np.where(both, dist < touch, False))

    mutex_steps = 0
    for region in log.scenario.regions:
        inside = np.zeros_like(active)
        for c in range(n_cars):
            pid = int(paths[c])
            if region.crosses(pid):
                s_in, s_out = region.intervals[pid]
                inside[:, c] = active[:, c] & (s[:, c] + r > s_in) & (s[:, c] - r < s_out)
        mutex_steps += int(np.sum(inside.sum(axis=1) >= 2))

    stopped = (v < EPS_V) & active
    nobody_moving = active.any(axis=1) & np.all(~active | stopped, axis=1)
    deadlock = _longest_run(nobody_moving) * dt >= T_DEADLOCK
    max_wait = max((_longest_run(stopped[:, c]) for c in range(n_cars)), default=0) * dt

    finished = log.finished_at
    all_finished = len(finished) == n_cars
    t_end = n_steps * dt
    time_to_clear = max(finished.values()) if all_finished else math.nan
    cbf = _grid(log, "cbf")
    fail_safe = _grid(log, "fail_safe").astype(bool)
    st = log.channel
    delays = np.asarray(st.delays) if st and st.delays else None

    return {
        "scenario": log.scenario.name, "variant": log.variant, "seed": log.seed,
        "min_h": min_h, "violations": violations, "collisions": collisions,
        "mutex_violations": mutex_steps * dt,
        "deadlock": bool(deadlock or not all_finished), "max_wait": max_wait,
        "all_finished": all_finished, "n_finished": len(finished),
        "time_to_clear": time_to_clear,
        "mean_speed": float(v[active].mean()) if active.any() else 0.0,
        "cars_per_minute": len(finished) / ((time_to_clear if all_finished else t_end) / 60.0),
        "qp_infeasible_count": int(np.sum((cbf == "INFEASIBLE_FALLBACK") & active)),
        "fail_safe_stops": _episodes(fail_safe & stopped),
        "msgs_sent": st.sent if st else 0, "msgs_dropped": st.dropped if st else 0,
        "msgs_delivered": st.delivered if st else 0,
        "delay_p50": float(np.percentile(delays, 50)) if delays is not None else math.nan,
        "delay_p95": float(np.percentile(delays, 95)) if delays is not None else math.nan,
    }
