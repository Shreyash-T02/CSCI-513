"""One car: wires coord_core together (ARCHITECTURE.md §3).

The same Agent runs in fastsim (one object per car) and in the ROS 2 coord_agent node
(one process per car), so the two environments execute identical decision code.

    inbox -> PeerTable -> LockClient -> NominalController -> cbf_filter -> u
                                                          own state -> CarState -> outbox

Honest decentralization: an Agent holds no reference to the world or to other agents.
`step` receives only this car's own true state and its own inbox.

Variants (SCENARIO_SIM.md §A.4):
    full           lock + CBF + latency margin r(τ) with fail-safe
    cbf_only       no lock (stop line never set), CBF with margin
    cbf_no_margin  lock + CBF with dead reckoning, but no r(τ) and no UNKNOWN cutoff
    fifo_only      lock, no CBF; only the stop line is enforced
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, replace
from typing import TYPE_CHECKING, Any

from coord_core.cbf_api import CbfStatus, EgoState, StopLine, _stop_bound, cbf_filter
from coord_core.lock.protocol import LockClient
from coord_core.lock.regions import Region
from coord_core.margin import predict_own
from coord_core.messages import BROADCAST, CarState, LockMsg
from coord_core.nominal import NominalController
from coord_core.peer_table import PeerTable

if TYPE_CHECKING:
    from coord_core.config import Params

VARIANTS = ("full", "cbf_only", "cbf_no_margin", "fifo_only")
GONE = (1e6, 1e6)        # where a car that has left the map reports itself


def actuation_delay_steps(params: Params) -> int:
    """t_act expressed in control steps; the world delays commands by the same amount."""
    return int(round(params.vehicle.t_act / params.dt))


@dataclass(frozen=True)
class OwnState:
    """What a car measures about itself (sim ground truth here, SLAM on hardware)."""
    path_id: int
    s: float
    v: float
    x: float
    y: float
    yaw: float
    finished: bool = False
    stamp: float | None = None


class Agent:
    def __init__(self, car_id: int, path_id: int, regions: list[Region], params: Params,
                 variant: str = "full", v_des: float = 0.5, radius: float | None = None, public_routes=None):
        if variant not in VARIANTS:
            raise ValueError(f"unknown variant {variant!r}; choose from {VARIANTS}")
        self.car_id = car_id
        self.path_id = path_id
        self.public_routes = ({pid: tuple(tuple(map(float, xy)) for xy in path.points)
                               for pid, path in public_routes.items()} if public_routes is not None else None)
        self.params = params
        self.variant = variant
        self.v_des = v_des
        self.radius = params.vehicle.radius if radius is None else radius
        self.peers = PeerTable(car_id)
        self.lock = LockClient(car_id, regions, params) if variant != "cbf_only" else None
        self.nominal = NominalController(v_des, params)
        self.seq = 0
        self.last_state_t = -math.inf
        # Commands already issued but not yet acting on the car (actuation delay t_act).
        self.delay_steps = actuation_delay_steps(params)
        self.in_flight: deque[float] = deque([0.0] * self.delay_steps)

    def _eta(self, own: OwnState, t: float):
        def eta(region: Region) -> tuple[float, float]:
            s_in, s_out = region.s_enter(self.path_id), region.s_exit(self.path_id)
            enter = t + max(s_in - self.radius - own.s, 0.0) / self.v_des
            leave = t + max(s_out + self.radius - own.s, 0.0) / self.v_des
            return enter, leave
        return eta

    def step(self, t: float, own: OwnState,
             inbox: list[Any]) -> tuple[tuple[float, float], list[tuple[Any, int]], dict]:
        p = self.params
        lock_msgs: list[LockMsg] = []
        for msg in inbox:
            if isinstance(msg, CarState):
                self.peers.update(msg, t)
            else:
                lock_msgs.append(msg)

        # cbf_no_margin still dead-reckons (the default) but drops r(τ) and the UNKNOWN
        # cutoff, so it is the ablation of exactly the margin.
        views = self.peers.views(t, p, use_margin=self.variant != "cbf_no_margin")

        outbox: list[tuple[Any, int]] = []
        stop_line: StopLine | None = None
        lock_status: dict = {"fail_safe": False, "regions": {}}
        if self.lock is not None:
            stop_line, msgs, lock_status = self.lock.step(
                t, self.path_id, own.s, self.radius, self._eta(own, t), views, lock_msgs,
                v=own.v)
            outbox += [(m, m.to_id) for m in msgs]

        if t - self.last_state_t >= 1.0 / p.rates.state_rate_hz - 1e-9:
            self.seq += 1
            self.last_state_t = t
            gone = own.finished
            outbox.append((CarState(
                car_id=self.car_id, seq=self.seq, stamp=t if own.stamp is None else own.stamp,
                p=GONE if gone else (own.x, own.y),
                v=(0.0, 0.0) if gone else (own.v * math.cos(own.yaw), own.v * math.sin(own.yaw)),
                # Receivers use this in r(τ) as an acceleration-*magnitude* bound, so it
                # must cover braking too (INTERFACES.md §2.1, question Q4).
                a_max=max(p.vehicle.a_max, p.vehicle.a_brake, p.vehicle.a_bound),
                radius=self.radius,
                heading=own.yaw,
                path_id=self.path_id, s=own.s + (1e6 if gone else 0.0)), BROADCAST))

        if own.finished:
            return (0.0, 0.0), outbox, {"lock": lock_status, "cbf": "OK", "min_h": math.inf}

        u_nom = self.nominal(own.v)
        # Predict our own state to when the new command will start acting, by replaying
        # the commands still in flight (ARCHITECTURE.md §5).
        ego = EgoState(own.x, own.y, own.yaw, own.v, 0.0, self.path_id, own.s, self.radius)
        if p.cbf.backend == 'lane_qp' and self.public_routes is not None:
            ego = replace(ego, lane_context={'routes': self.public_routes,
                          's_current': own.s, 'p_current': (own.x, own.y),
                          'reports': {peer.car_id: self.peers.latest(peer.car_id) for peer in views}})
        for a in self.in_flight:
            ego = predict_own(ego, (a, 0.0), p.dt, p.vehicle.v_max)
        if self.variant == "fifo_only":
            bound = math.inf if stop_line is None else _stop_bound(ego, stop_line, p)[0]
            a = max(min(u_nom[0], bound), -p.vehicle.a_brake)
            u, status, diag = (a, 0.0), (CbfStatus.OK if a == u_nom[0] else CbfStatus.ACTIVE), \
                {"min_h": math.inf}
        else:
            u, status, diag = cbf_filter(ego, views, u_nom, stop_line, p)
        if self.delay_steps:
            self.in_flight.popleft()
            self.in_flight.append(u[0])
        return u, outbox, {"lock": lock_status, "cbf": status.name, "min_h": diag["min_h"],
                           "cbf_details": diag}
