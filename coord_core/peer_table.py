"""Latest state per peer, its age, dead reckoning and the UNKNOWN cutoff.

The table only ever holds what arrived in this car's inbox. Ages use the receiving
car's clock: τ = t_now - stamp + ε.
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

from coord_core.cbf_api import PeerView
from coord_core.margin import r_tau
from coord_core.messages import CarState

if TYPE_CHECKING:
    from coord_core.config import Params
    from coord_core.lock.regions import Region


class PeerTable:
    def __init__(self, own_id: int):
        self.own_id = own_id
        self._latest: dict[int, CarState] = {}
        self._t_recv: dict[int, float] = {}

    def update(self, state: CarState, t_recv: float) -> bool:
        """Store `state` unless it is ours or not newer than what we have."""
        if state.car_id == self.own_id:
            return False
        old = self._latest.get(state.car_id)
        if old is not None and state.seq <= old.seq:
            return False
        self._latest[state.car_id] = state
        self._t_recv[state.car_id] = t_recv
        return True

    def ids(self) -> list[int]:
        return sorted(self._latest)

    def latest(self, car_id: int) -> CarState | None:
        return self._latest.get(car_id)

    def views(self, t_now: float, params: Params, use_margin: bool = True,
              dead_reckon: bool | None = None) -> list[PeerView]:
        if dead_reckon is None:
            dead_reckon = params.network.dead_reckon
        out = []
        for cid in self.ids():
            st = self._latest[cid]
            tau = max(t_now - st.stamp, 0.0) + params.network.clock_eps
            known = tau <= params.network.tau_max or not use_margin
            # An UNKNOWN peer is extrapolated no further than tau_max. Its margin is then
            # fixed at v_max tau_max + r(tau_max) (cbf_api.unknown_peer_margin), which
            # covers the extrapolation, so a silent peer is never assumed to have moved on:
            # a car that stopped and then went quiet stays an obstacle where it last was.
            tau_dr = tau if known else params.network.tau_max
            if dead_reckon:
                p = (st.p[0] + st.v[0] * tau_dr, st.p[1] + st.v[1] * tau_dr)
                s = st.s + math.hypot(*st.v) * tau_dr
            else:
                p, s = st.p, st.s
            margin = r_tau(tau, st.a_max, math.hypot(*st.v), dead_reckon) if use_margin else 0.0
            out.append(PeerView(car_id=cid, p=p, v=st.v, radius=st.radius, tau=tau,
                                margin=margin, known=known, path_id=st.path_id, s=s,
                                s_meas=st.s))
        return out

    def contenders(self, region: Region, t_now: float, params: Params) -> list[PeerView]:
        """Peers whose path crosses `region` and that have not reported leaving it.

        Leaving is judged on the peer's own reported position, never on dead reckoning:
        extrapolating a peer out of the region could grant the lock while it is still
        inside.
        """
        return [pv for pv in self.views(t_now, params)
                if region.crosses(pv.path_id)
                and not region.passed(pv.path_id, pv.s_reported, pv.radius)]
