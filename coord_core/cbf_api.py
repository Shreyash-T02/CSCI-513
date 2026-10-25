"""The cbf_filter contract (INTERFACES.md §3) and a stub implementation.

This is the only point where the concurrency layer and the CBF teammate's code meet.
The stub is a closed-form CBF on a double integrator along the path: one constraint per
peer and one for the stop line, and it applies the most restrictive acceleration bound.
It is only good enough to run the concurrency experiments; swapping in the real filter
means replacing the body of `cbf_filter`.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from enum import Enum
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from coord_core.config import Params

V_EPS = 1e-3
# The filter runs at discrete steps and holds u in between; the continuous-time barrier
# condition can then be overshot by O(a dt²). This buffer (m) absorbs that at 20 Hz.
SAMPLING_BUFFER = 0.02


@dataclass(frozen=True)
class EgoState:
    """Σ2 state of this car, already predicted forward by t_act."""
    x: float
    y: float
    yaw: float
    v: float
    steer: float
    path_id: int
    s: float
    radius: float = 0.2


@dataclass(frozen=True)
class PeerView:
    """One peer as seen by this car, produced by PeerTable."""
    car_id: int
    p: tuple[float, float]       # dead-reckoned to t_now
    v: tuple[float, float]
    radius: float
    tau: float                   # message age including ε
    margin: float                # r(τ); add to d_min for this peer
    known: bool                  # False when tau > tau_max
    path_id: int = -1
    s: float = 0.0               # dead-reckoned arc length along path_id
    s_meas: float = math.nan     # arc length the peer itself last measured and reported

    @property
    def s_reported(self) -> float:
        """Use this, not the extrapolated `s`, to decide a peer has *left* somewhere."""
        return self.s if math.isnan(self.s_meas) else self.s_meas


@dataclass(frozen=True)
class StopLine:
    """Active whenever this car does not hold the region lock."""
    region: int
    s_stop: float


class CbfStatus(Enum):
    OK = 0                       # u_nom passed through unchanged
    ACTIVE = 1                   # u_nom was modified
    INFEASIBLE_FALLBACK = 2      # constraints conflict -> max braking


def unknown_peer_margin(params: Params) -> float:
    """Worst-case margin for a peer we have not heard from within tau_max."""
    from coord_core.margin import r_tau
    tau = params.network.tau_max
    return params.vehicle.v_max * tau + r_tau(tau, params.vehicle.a_max)


def _peer_bound(ego: EgoState, peer: PeerView, params: Params) -> tuple[float, float]:
    """Upper bound on ego acceleration from one peer, and that pair's barrier value h.

    h = |p_j - p| - D - (v cosθ)⁺² / (2 a_brake), where D is the required center gap
    and θ the angle between ego heading and the line of sight. Only the ego's own
    acceleration enters, so the constraint dh/dt >= -α h is linear in a.
    """
    margin = peer.margin if peer.known else unknown_peer_margin(params)
    gap_req = ego.radius + peer.radius + params.cbf.d_min + margin + SAMPLING_BUFFER
    dx, dy = peer.p[0] - ego.x, peer.p[1] - ego.y
    dist = math.hypot(dx, dy)
    if dist < 1e-9:
        return -math.inf, -gap_req
    nx, ny = dx / dist, dy / dist
    ex, ey = math.cos(ego.yaw), math.sin(ego.yaw)
    cos_t = ex * nx + ey * ny
    closing = ego.v * cos_t - (peer.v[0] * nx + peer.v[1] * ny)
    a_brake = params.vehicle.a_brake
    toward = max(ego.v * cos_t, 0.0)
    h = dist - gap_req - toward ** 2 / (2.0 * a_brake)
    gain = toward * cos_t / a_brake          # dh/da
    rhs = params.cbf.alpha * h - closing     # need -gain * a >= -rhs  ->  a <= rhs / gain
    if gain <= V_EPS:
        # Our acceleration barely affects this pair (we are stopped or not heading at
        # the peer). Only forbid creeping toward a peer that is already too close.
        return (0.0 if cos_t > 0.0 and h < 0.0 else math.inf), h
    return rhs / gain, h


def _stop_bound(ego: EgoState, stop_line: StopLine, params: Params) -> tuple[float, float]:
    """Barrier h_stop = s_stop - s - v² / (2 a_brake) >= 0, enforced in discrete time.

    Returns the largest acceleration that, held for one control step dt, still leaves
    h_stop >= 0 afterwards (so full braking from there stops before the line). This is
    exact for the double integrator, so the line holds at any step size.
    """
    a_brake = params.vehicle.a_brake
    dt = params.dt
    line = stop_line.s_stop - SAMPLING_BUFFER
    s, v = ego.s, ego.v
    h = line - s - v * v / (2.0 * a_brake)
    if v <= V_EPS:
        return (math.inf if h >= 0.0 else 0.0), h       # stopped: hold, do not creep
    # h after one step at accel a (while v stays >= 0) is -(A a² + B a + C).
    A = dt * dt / (2.0 * a_brake)
    B = dt * dt / 2.0 + v * dt / a_brake
    C = s + v * dt + v * v / (2.0 * a_brake) - line
    disc = B * B - 4.0 * A * C
    if disc >= 0.0:
        a_max_safe = (-B + math.sqrt(disc)) / (2.0 * A)
        if v + a_max_safe * dt >= 0.0:
            return a_max_safe, h
    # Stopping within this step: need s + v² / (2 |a|) <= line.
    room = line - s
    if room <= 0.0:
        # Past the buffered line but still short of the real one: brake hard.
        return (-a_brake if s < stop_line.s_stop else -math.inf), h
    return -v * v / (2.0 * room), h


def cbf_filter(ego: EgoState, peers: list[PeerView], u_nom: tuple[float, float],
               stop_line: StopLine | None,
               params: Params) -> tuple[tuple[float, float], CbfStatus, dict]:
    """Minimally modify u_nom = (accel, steer) so every barrier stays non-negative.

    Never raises. When the bounds cannot be met within the braking limit it returns
    max braking and INFEASIBLE_FALLBACK.
    """
    t0 = time.perf_counter()
    a_brake = params.vehicle.a_brake
    a_ub = math.inf
    min_h = math.inf
    active: list[str] = []
    bounds: list[tuple[str, float, float]] = []
    for peer in peers:
        bound, h = _peer_bound(ego, peer, params)
        bounds.append((f"peer{peer.car_id}", bound, h))
    if stop_line is not None:
        bound, h = _stop_bound(ego, stop_line, params)
        bounds.append((f"stop{stop_line.region}", bound, h))
    for name, bound, h in bounds:
        min_h = min(min_h, h)
        if bound < u_nom[0]:
            active.append(name)
        a_ub = min(a_ub, bound)

    if a_ub < -a_brake - 1e-6:
        u, status = (-a_brake, u_nom[1]), CbfStatus.INFEASIBLE_FALLBACK
    elif a_ub < -a_brake:
        u, status = (-a_brake, u_nom[1]), CbfStatus.ACTIVE      # on the braking curve
    elif a_ub < u_nom[0]:
        u, status = (a_ub, u_nom[1]), CbfStatus.ACTIVE
    else:
        u, status = u_nom, CbfStatus.OK
    diag = {"min_h": min_h, "active": active, "solve_time_s": time.perf_counter() - t0}
    return u, status, diag
