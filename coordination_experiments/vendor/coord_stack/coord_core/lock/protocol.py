"""LockClient: Ricart-Agrawala mutual exclusion with leases and fencing (ARCHITECTURE.md §4).

Each car keeps its own replica of "who goes next". There is no shared queue and no
leader. Per region, a car moves through

    IDLE -> WAITING_ACKS -> GRANTED -> INSIDE -> RELEASED

and holds its stop line ON in every state except GRANTED and INSIDE.

Rules, all local:

- Priority is (eta_enter, car_id), with eta_enter frozen at the epoch's first REQUEST.
  To keep the order consistent with causality (the role Lamport clocks play in plain
  Ricart-Agrawala), a car that has already ACKed an outstanding request freezes its own
  eta_enter strictly after that request's. Without this, two cars that ACKed each other
  while idle could both wait forever.
- A REQUEST is ACKed at once if the receiver is not contending or the requester has
  priority. Otherwise (receiver GRANTED, INSIDE, or ahead in the order) the ACK is
  deferred until the receiver releases.
- GRANTED needs: an ACK for the current epoch from every contender (every peer on a path
  through the region that has not fully left it), no contender UNKNOWN (fail-safe), no
  peer's last-reported (not dead-reckoned) footprint inside the region, and a request
  outstanding for at least the discovery time tau_max + 1/state_rate_hz.
  Under the delivery bound (every message arrives within tau_max), any live contender has been heard by then. Without this, two
  cars that start inside the approach zone both see an empty peer table and both grant.
- Messages from an older epoch than the highest seen from that sender are dropped
  (fencing), so a late ACK or REQUEST cannot create a second holder.
- A GRANTED car whose worst-case stopping reach meets the entry boundary is
  committed and treated as INSIDE: no lease expiry until it reports having passed.
  The reach includes bounded positive acceleration in flight, then braking from
  the increased speed; see _committed below.
- A GRANTED car whose lease runs out before it enters, and that can still stop outside,
  gives the grant back (RELEASE plus its deferred ACKs) and requests again with a new epoch.

`step` performs no I/O: it consumes the inbox, updates the replica and returns the stop
line and the messages to send.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import TYPE_CHECKING, Callable, Iterable

from coord_core.cbf_api import PeerView, StopLine
from coord_core.lock.ordering import priority
from coord_core.lock.regions import Region
from coord_core.messages import BROADCAST, LockKind, LockMsg

if TYPE_CHECKING:
    from coord_core.config import Params

ETA_BUMP = 1e-3        # s; how far after an already-ACKed request our ETA is frozen
RELEASE_RESENDS = 2    # extra RELEASE copies, one per request_period


class LockState(Enum):
    IDLE = "IDLE"
    WAITING_ACKS = "WAITING_ACKS"
    GRANTED = "GRANTED"
    INSIDE = "INSIDE"
    RELEASED = "RELEASED"


HOLDING = (LockState.GRANTED, LockState.INSIDE)


@dataclass
class _RegionLock:
    region: Region
    state: LockState = LockState.IDLE
    epoch: int = 0
    eta_enter: float = math.inf
    eta_exit: float = math.inf
    acks: set[int] = field(default_factory=set)
    last_send: float = -math.inf
    requested_at: float = math.inf          # start of the current epoch's request
    lease_until: float = math.inf
    release_resends: int = 0
    # requester -> (epoch, eta_enter) of a request we deferred / already ACKed
    deferred: dict[int, tuple[int, float]] = field(default_factory=dict)
    acked: dict[int, tuple[int, float]] = field(default_factory=dict)
    max_epoch: dict[int, int] = field(default_factory=dict)  # fencing, per sender
    waiting_on: dict = field(default_factory=dict)


EtaFn = Callable[[Region], "tuple[float, float]"]


class LockClient:
    def __init__(self, car_id: int, regions: Iterable[Region], params: Params):
        self.car_id = car_id
        self.params = params
        self.locks = {r.id: _RegionLock(region=r) for r in regions}
        # How long a request must be out before a grant: long enough to hear every live
        # contender's state or request under the delivery bound tau_max.
        self.discovery = params.network.tau_max + 1.0 / params.rates.state_rate_hz

    # -- helpers -----------------------------------------------------------------

    def state(self, region_id: int) -> LockState:
        return self.locks[region_id].state

    def _msg(self, kind: LockKind, rl: _RegionLock, t: float, to_id: int = BROADCAST,
             epoch: int | None = None) -> LockMsg:
        if kind is LockKind.REQUEST:
            return LockMsg(kind, rl.region.id, self.car_id, BROADCAST, rl.epoch,
                           rl.eta_enter, rl.eta_exit, t)
        return LockMsg(kind, rl.region.id, self.car_id, to_id,
                       rl.epoch if epoch is None else epoch, stamp=t)

    def _flush_deferred(self, rl: _RegionLock, t: float, out: list[LockMsg]) -> None:
        for requester, (epoch, eta_enter) in sorted(rl.deferred.items()):
            out.append(self._msg(LockKind.ACK, rl, t, to_id=requester, epoch=epoch))
            rl.acked[requester] = (epoch, eta_enter)
        rl.deferred.clear()

    def _committed(self, region: Region, path_id: int, s: float, v: float,
                   radius: float) -> bool:
        """True when stopping with the whole footprint outside cannot be guaranteed.

        Allow positive acceleration throughout the actuation delay, then brake from
        the increased speed. The uncapped envelope is conservative even if the
        vehicle reaches v_max during the delay; no queue contents are assumed."""
        veh = self.params.vehicle
        v = max(v, 0.0)
        delay = max(veh.t_act, round(veh.t_act / self.params.dt) * self.params.dt)
        speed_at_brake = v + veh.a_max * delay
        reach = (s + v * delay + 0.5 * veh.a_max * delay * delay
                 + speed_at_brake * speed_at_brake / (2.0 * veh.a_brake))
        return reach >= region.s_enter(path_id) - radius

    def _contending(self, rl: _RegionLock) -> bool:
        return rl.state in (LockState.WAITING_ACKS, LockState.GRANTED, LockState.INSIDE)

    # -- message handling ----------------------------------------------------------

    def _on_message(self, msg: LockMsg, t: float, crosses_mine: bool,
                    out: list[LockMsg]) -> None:
        rl = self.locks.get(msg.region)
        if rl is None or msg.from_id == self.car_id:
            return
        sender = msg.from_id

        if msg.kind is LockKind.ACK:
            if (msg.to_id == self.car_id and msg.epoch == rl.epoch
                    and rl.state is LockState.WAITING_ACKS):
                rl.acks.add(sender)
            return

        # REQUEST and RELEASE carry the sender's own epoch: fence old ones.
        if msg.epoch < rl.max_epoch.get(sender, -1):
            return
        rl.max_epoch[sender] = msg.epoch

        if msg.kind is LockKind.RELEASE:
            if rl.acked.get(sender, (math.inf,))[0] <= msg.epoch:
                del rl.acked[sender]
            if rl.deferred.get(sender, (math.inf,))[0] <= msg.epoch:
                del rl.deferred[sender]
            return

        # REQUEST
        theirs = priority(msg.eta_enter, sender)
        if rl.acked.get(sender, (None,))[0] == msg.epoch:
            out.append(self._msg(LockKind.ACK, rl, t, to_id=sender, epoch=msg.epoch))
            return
        if not self._contending(rl) or (
                rl.state is LockState.WAITING_ACKS
                and theirs < priority(rl.eta_enter, self.car_id)):
            out.append(self._msg(LockKind.ACK, rl, t, to_id=sender, epoch=msg.epoch))
            if crosses_mine and rl.state is not LockState.RELEASED:
                rl.acked[sender] = (msg.epoch, msg.eta_enter)
            rl.deferred.pop(sender, None)
        else:
            rl.deferred[sender] = (msg.epoch, msg.eta_enter)

    # -- main step -----------------------------------------------------------------

    def step(self, t: float, path_id: int, s: float, radius: float, eta: EtaFn,
             peers: list[PeerView],
             inbox: Iterable[LockMsg], v: float = 0.0
             ) -> tuple[StopLine | None, list[LockMsg], dict]:
        """Advance the lock replica by one control cycle.

        `eta(region)` gives this car's current (eta_enter, eta_exit) for a region; it is
        only read when a new epoch starts or a grant is issued. `v` is this car's own
        speed, used to decide whether a GRANTED car is already committed to entering.
        """
        p = self.params
        out: list[LockMsg] = []
        for msg in inbox:
            rl = self.locks.get(msg.region)
            crosses = rl is not None and rl.region.crosses(path_id) and not \
                rl.region.passed(path_id, s, radius)
            self._on_message(msg, t, crosses, out)

        stop_line: StopLine | None = None
        status: dict = {"fail_safe": False, "regions": {}}
        for rl in self.locks.values():
            region = rl.region
            mine = region.crosses(path_id)
            # "Left the region" uses the peer's reported position, never dead reckoning.
            contenders = {pv.car_id: pv for pv in peers
                          if region.crosses(pv.path_id)
                          and not region.passed(pv.path_id, pv.s_reported, pv.radius)}
            left = {pv.car_id for pv in peers
                    if region.crosses(pv.path_id)
                    and region.passed(pv.path_id, pv.s_reported, pv.radius)}
            # A peer seen leaving the region no longer constrains our ETA ordering.
            for cid in [c for c in rl.acked if c in left]:
                del rl.acked[cid]
            # Requesters we have no state for yet still count, as UNKNOWN contenders.
            unseen = (set(rl.acked) | set(rl.deferred)) - set(contenders) - left

            if not mine:
                continue

            if rl.state is LockState.IDLE and region.in_approach(
                    path_id, s, p.lock.approach_horizon):
                self._start_epoch(rl, t, eta, out)
            elif rl.state is LockState.IDLE and region.inside(path_id, s, radius):
                self._start_epoch(rl, t, eta, out)   # spawned late; request anyway

            if rl.state is LockState.WAITING_ACKS:
                if t - rl.last_send >= p.lock.request_period - 1e-9:
                    out.append(self._msg(LockKind.REQUEST, rl, t))
                    rl.last_send = t
                missing = sorted(c for c in set(contenders) | unseen if c not in rl.acks)
                unknown = sorted({c for c, pv in contenders.items() if not pv.known} | unseen)
                # Reported, not dead-reckoned: extrapolation can carry a peer that is
                # still inside past s_exit (or a peer stopped at its line into the region).
                occupied = sorted(c for c, pv in contenders.items()
                                  if region.inside(pv.path_id, pv.s_reported, pv.radius))
                blocked_unknown = bool(unknown) and p.lock.fail_safe_on_unknown
                discovering = t - rl.requested_at < self.discovery - 1e-9
                rl.waiting_on = {"missing": missing, "unknown": unknown,
                                 "occupied": occupied, "discovering": discovering}
                if blocked_unknown:
                    status["fail_safe"] = True
                if not missing and not blocked_unknown and not occupied and not discovering:
                    rl.state = LockState.GRANTED
                    rl.lease_until = eta(region)[1] + p.lock.lease_slack
                    rl.waiting_on = {}

            if rl.state is LockState.GRANTED:
                if region.inside(path_id, s, radius) or self._committed(
                        region, path_id, s, v, radius):
                    # Physically in, or unable to guarantee stopping outside under the
                    # bounded delay envelope: conservatively hold like INSIDE
                    # (no lease expiry) until it reports having passed.
                    rl.state = LockState.INSIDE
                elif t > rl.lease_until:
                    # Lease ran out before we got in: give it back, ask again.
                    out.append(self._msg(LockKind.RELEASE, rl, t))
                    self._flush_deferred(rl, t, out)
                    rl.state = LockState.IDLE
                    self._start_epoch(rl, t, eta, out)

            if rl.state is LockState.INSIDE and region.passed(path_id, s, radius):
                rl.state = LockState.RELEASED
                out.append(self._msg(LockKind.RELEASE, rl, t))
                rl.last_send = t
                rl.release_resends = RELEASE_RESENDS
                self._flush_deferred(rl, t, out)
            elif (rl.state is LockState.RELEASED and rl.release_resends > 0
                  and t - rl.last_send >= p.lock.request_period - 1e-9):
                out.append(self._msg(LockKind.RELEASE, rl, t))
                rl.last_send = t
                rl.release_resends -= 1

            if rl.state not in (*HOLDING, LockState.RELEASED) and s < region.s_enter(path_id):
                line = StopLine(region.id, region.s_stop(path_id))
                if stop_line is None or line.s_stop < stop_line.s_stop:
                    stop_line = line

            status["regions"][region.id] = {"state": rl.state.value, "epoch": rl.epoch,
                                            **rl.waiting_on}
        return stop_line, out, status

    def _start_epoch(self, rl: _RegionLock, t: float, eta: EtaFn,
                     out: list[LockMsg]) -> None:
        eta_enter, eta_exit = eta(rl.region)
        # Order ourselves after every request we already ACKed (causality).
        for _, (_, other_eta) in rl.acked.items():
            if other_eta + ETA_BUMP > eta_enter:
                eta_exit += other_eta + ETA_BUMP - eta_enter
                eta_enter = other_eta + ETA_BUMP
        rl.epoch += 1
        rl.eta_enter, rl.eta_exit = eta_enter, eta_exit
        rl.acks = set()
        rl.state = LockState.WAITING_ACKS
        rl.lease_until = math.inf
        rl.requested_at = t
        out.append(self._msg(LockKind.REQUEST, rl, t))
        rl.last_send = t
