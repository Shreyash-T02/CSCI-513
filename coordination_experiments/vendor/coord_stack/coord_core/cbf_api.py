"""The cbf_filter contract (INTERFACES.md §3) and selectable lane filters.

This is the only point where the concurrency layer and the CBF teammate's code meet.
The stub is a closed-form CBF on a double integrator along the path: one constraint per
peer and one for the stop line, and it applies the most restrictive acceleration bound.
It is only good enough to run the concurrency experiments; swapping in the real filter
means replacing the body of `cbf_filter`.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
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
    lane_context: dict | None = field(default=None, repr=False, compare=False)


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
    accel_bound: float = 0.0     # peer acceleration-magnitude bound; not its braking guarantee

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
    v = params.vehicle
    return v.v_max * tau + r_tau(tau, max(v.a_max, v.a_brake, v.a_bound))


def _brake_to_line(v: float, room: float, a_brake: float, dt: float,
                   slack: float = 0.0) -> float:
    """Largest acceleration that, held for one step dt, still lets full braking stop
    within `room` metres. Exact for the double integrator, so it holds at any step size.

    `slack` is extra room beyond `room` that may be used only for emergency braking.
    """
    if v <= V_EPS:
        return math.inf if room >= 0.0 else 0.0          # stopped: hold, do not creep
    # Distance used after one step at accel a, then full braking: A a² + B a + C0.
    A = dt * dt / (2.0 * a_brake)
    B = dt * dt / 2.0 + v * dt / a_brake
    C = v * dt + v * v / (2.0 * a_brake) - room
    disc = B * B - 4.0 * A * C
    if disc >= 0.0:
        a_safe = (-B + math.sqrt(disc)) / (2.0 * A)
        if v + a_safe * dt >= 0.0:
            return a_safe
    # Stopping within this step: need v² / (2 |a|) <= room.
    if room <= 0.0:
        return -a_brake if room + slack > 0.0 else -math.inf
    return -v * v / (2.0 * room)


def _peer_bound(ego: EgoState, peer: PeerView, params: Params) -> tuple[float, float]:
    """Upper bound on ego acceleration from one peer, and that pair's barrier value h.

    The peer becomes a virtual stop line on the ego's heading: the along-track distance
    to first contact at the required center gap D. If the peer is moving toward us, its
    own braking distance is taken off (it runs the same filter). A peer drifting
    sideways is swept over our stopping time, so a crossing car is seen before it
    enters our lane. Diagnostic h = |p_j - p| - D - (v cosθ)⁺² / (2 a_brake).
    """
    a_brake, dt = params.vehicle.a_brake, params.dt
    margin = peer.margin if peer.known else unknown_peer_margin(params)
    gap_req = ego.radius + peer.radius + params.cbf.d_min + margin + SAMPLING_BUFFER
    dx, dy = peer.p[0] - ego.x, peer.p[1] - ego.y
    dist = math.hypot(dx, dy)
    ex, ey = math.cos(ego.yaw), math.sin(ego.yaw)
    along = dx * ex + dy * ey
    lateral = -dx * ey + dy * ex
    toward = max(ego.v * along / dist, 0.0) if dist > 1e-9 else ego.v
    h = dist - gap_req - toward ** 2 / (2.0 * a_brake)

    if along <= 0.0:
        return math.inf, h                  # behind us; driving forward only opens the gap
    # Peer velocity in our frame: toward us along the heading, and sideways toward our lane.
    v_along = -(peer.v[0] * ex + peer.v[1] * ey)
    v_side = peer.v[0] * -ey + peer.v[1] * ex
    closing_side = max(-v_side if lateral > 0 else v_side, 0.0)
    t_stop = ego.v / a_brake + dt
    lat_eff = max(abs(lateral) - closing_side * t_stop, 0.0)
    if lat_eff >= gap_req:
        return math.inf, h                  # it will not be in our corridor in time
    contact = along - math.sqrt(gap_req ** 2 - lat_eff ** 2)
    v_in = max(v_along, 0.0)
    # The peer also needs one step plus its actuation delay before its brakes bite.
    room = contact - v_in ** 2 / (2.0 * a_brake) - v_in * (dt + params.vehicle.t_act)
    return _brake_to_line(ego.v, room, a_brake, dt, slack=SAMPLING_BUFFER), h


def _stop_bound(ego: EgoState, stop_line: StopLine, params: Params) -> tuple[float, float]:
    """Barrier h_stop = s_stop - s - v² / (2 a_brake) >= 0, enforced in discrete time."""
    a_brake = params.vehicle.a_brake
    room = stop_line.s_stop - SAMPLING_BUFFER - ego.s
    h = room - ego.v ** 2 / (2.0 * a_brake)
    return _brake_to_line(ego.v, room, a_brake, params.dt, slack=SAMPLING_BUFFER), h


def _legacy_filter(ego: EgoState, peers: list[PeerView], u_nom: tuple[float, float],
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


def cbf_filter(ego: EgoState, peers: list[PeerView], u_nom: tuple[float, float],
               stop_line: StopLine | None,
               params: Params) -> tuple[tuple[float, float], CbfStatus, dict]:
    """Run the selected backend through the existing scheduler/control contract."""
    if params.cbf.backend == "lane_qp":
        from coord_core.cbf.lane import lane_filter
        return lane_filter(ego, peers, u_nom, stop_line, params)
    u, status, diag = _legacy_filter(ego, peers, u_nom, stop_line, params)
    diag["backend"] = "legacy"
    return u, status, diag
