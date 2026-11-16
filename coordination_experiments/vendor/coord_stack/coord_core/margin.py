"""Latency margin r(τ) and own-state forward prediction (ARCHITECTURE.md §5)."""

from __future__ import annotations

import math
from dataclasses import replace

from coord_core.cbf_api import EgoState


def r_tau(tau: float, a_max: float, v_rel: float | None = None,
          dead_reckon: bool = True) -> float:
    """Radius around a peer's (extrapolated) position that it can reach in `tau` seconds.

    Dead-reckoning with the reported velocity leaves only the unknown acceleration:
    r = a_max τ² / 2. Holding the last position also adds the distance covered at the
    reported speed: r = |v| τ + a_max τ² / 2.
    """
    tau = max(tau, 0.0)
    r = 0.5 * a_max * tau * tau
    if not dead_reckon:
        r += abs(v_rel or 0.0) * tau
    return r


def predict_own(ego: EgoState, u: tuple[float, float], t_act: float,
                v_max: float = math.inf) -> EgoState:
    """Advance ego along its path by `t_act` under acceleration u[0], without reversing."""
    a = u[0]
    v0 = ego.v
    if a < 0.0 and v0 + a * t_act < 0.0:
        t_stop = v0 / -a
        ds, v1 = v0 * t_stop / 2.0, 0.0
    else:
        v1 = min(v0 + a * t_act, v_max)
        ds = (v0 + v1) / 2.0 * t_act
    return replace(ego, x=ego.x + ds * math.cos(ego.yaw), y=ego.y + ds * math.sin(ego.yaw),
                   v=v1, s=ego.s + ds)
