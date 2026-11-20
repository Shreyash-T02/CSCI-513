"""Exhaustive bounded model check of the real LockClient (ARCHITECTURE.md §4.6).

Instead of a separate UPPAAL model that can drift from the code, this explores every
behaviour of the actual `coord_core.lock.protocol.LockClient` objects in a small world:

- N cars on lanes through one region, each driving at constant speed but never past its
  stop line without holding the lock.
- Every lock message (REQUEST / ACK / RELEASE) is delivered after a nondeterministic
  delay of 0..D steps (so any reordering within D), or lost while the loss budget K lasts.
- CarState is delivered one step late and never lost (a stated assumption: it keeps the
  state space finite; the randomized property test covers lossy state). At step 0 no
  state has arrived yet, so every car starts with an empty peer table.
- A car holding a grant may be held up (as the CBF can stop it for a peer) for up to S
  steps in total, chosen nondeterministically. That makes leases expire, which exercises
  RELEASE / re-request with a new epoch and therefore the epoch fencing.

Every reachable state is checked for mutual exclusion (at most one car GRANTED/INSIDE,
at most one car physically inside); every complete run must have all cars crossed by the
horizon (bounded liveness: no deadlock or starvation). States are deduplicated on a
canonical encoding, so the search is exhaustive up to (N, D, K, horizon).

    python -m verification.lockcheck --cars 2 --delay 2 --loss 1 --stalls 8
"""

from __future__ import annotations

import argparse
import copy
import itertools
import math
import time
from dataclasses import dataclass, field

from coord_core.config import load_params
from coord_core.lock.protocol import HOLDING, LockClient, LockState
from coord_core.lock.regions import Region
from coord_core.cbf_api import PeerView

DT = 0.1
SPEED = 1.0                     # 0.1 m per step
RADIUS = 0.05
S_ENTER, S_EXIT, STOP_OFFSET = 1.0, 1.2, 0.3


@dataclass
class World:
    t_step: int
    s: list[float]
    clients: list[LockClient]
    flight: list[tuple[int, int, object]]          # (deliver_step, dst, LockMsg)
    loss_left: int
    prev_s: list[float] | None = None    # CarState is one step late; None = nothing yet
    stall_left: int = 0


class Violation(AssertionError):
    pass


def _key(w: World) -> tuple:
    def lock_key(c: LockClient):
        rl = c.locks[0]
        return (rl.state.value, rl.epoch, round(rl.eta_enter, 6), frozenset(rl.acks),
                round(rl.last_send, 6) if math.isfinite(rl.last_send) else None,
                round(rl.lease_until, 6) if math.isfinite(rl.lease_until) else None,
                round(rl.requested_at, 6) if math.isfinite(rl.requested_at) else None,
                rl.release_resends, tuple(sorted(rl.deferred.items())),
                tuple(sorted(rl.acked.items())), tuple(sorted(rl.max_epoch.items())))
    flight = tuple(sorted((d, dst, m.kind.value, m.from_id, m.to_id, m.epoch)
                          for d, dst, m in w.flight))
    prev = None if w.prev_s is None else tuple(round(x, 6) for x in w.prev_s)
    return (w.t_step, tuple(round(x, 6) for x in w.s), prev,
            tuple(lock_key(c) for c in w.clients), flight, w.loss_left, w.stall_left)


def _views(w: World, i: int, n: int) -> list[PeerView]:
    if w.prev_s is None:
        return []
    out = []
    for j in range(n):
        if j == i:
            continue
        sj = w.prev_s[j]
        out.append(PeerView(car_id=j, p=(sj, float(j)), v=(SPEED, 0.0), radius=RADIUS, tau=DT,
                            margin=0.0, known=True, path_id=j, s=sj, s_meas=sj))
    return out


def check(n_cars: int = 2, max_delay: int = 1, loss: int = 1, horizon: int = 60,
          offsets: tuple[float, ...] | None = None, max_states: int = 2_000_000,
          stalls: int = 0) -> dict:
    p = load_params(overrides={"lock.request_period": 2 * DT, "lock.approach_horizon": 0.5,
                               "lock.lease_slack": 0.5})
    region = Region(0, {i: (S_ENTER, S_EXIT) for i in range(n_cars)}, stop_offset=STOP_OFFSET)
    s0 = list(offsets or [0.3 + 0.1 * i for i in range(n_cars)])
    start = World(0, s0, [LockClient(i, [region], p) for i in range(n_cars)], [], loss,
                  None, stalls)
    seen: set = set()
    stack = [start]
    stats = {"states": 0, "complete_runs": 0, "max_flight": 0}
    t0 = time.time()
    while stack:
        w = stack.pop()
        k = _key(w)
        if k in seen:
            continue
        seen.add(k)
        stats["states"] += 1
        if stats["states"] > max_states:
            raise RuntimeError(f"state budget {max_states} exceeded")

        holders = [c.car_id for c in w.clients if c.state(0) in HOLDING]
        inside = [i for i in range(n_cars) if region.inside(i, w.s[i], RADIUS)]
        if len(holders) > 1 or len(inside) > 1:
            raise Violation(f"mutual exclusion broken at step {w.t_step}: holders={holders} "
                            f"inside={inside} s={w.s}")
        done = all(region.passed(i, w.s[i], RADIUS) for i in range(n_cars))
        if done:
            stats["complete_runs"] += 1
            continue
        if w.t_step >= horizon:
            raise Violation(f"liveness: not all crossed by step {horizon}: s={w.s}, "
                            f"states={[c.state(0).value for c in w.clients]}")

        # Deterministic part of the step: deliver due messages, run every client.
        t = w.t_step * DT
        due = [(d, dst, m) for d, dst, m in w.flight if d <= w.t_step]
        rest = [(d, dst, m) for d, dst, m in w.flight if d > w.t_step]
        clients = copy.deepcopy(w.clients)
        sent = []
        new_s = list(w.s)
        for i, c in enumerate(clients):
            inbox = [m for _, dst, m in sorted(due, key=lambda e: (e[0], e[2].from_id,
                                                                   e[2].kind.value))
                     if dst == i]
            si = w.s[i]
            eta = (lambda si: lambda r: (t + max(S_ENTER - si, 0.0) / SPEED,
                                         t + max(S_EXIT + RADIUS - si, 0.0) / SPEED))(si)
            stop, out, _ = c.step(t, i, si, RADIUS, eta, _views(w, i, n_cars), inbox)
            for m in out:
                targets = [j for j in range(n_cars) if j != i] if m.to_id < 0 else [m.to_id]
                sent += [(j, m) for j in targets]
            target = si + SPEED * DT
            if stop is not None:
                target = min(target, stop.s_stop)
            new_s[i] = max(target, si)
        stats["max_flight"] = max(stats["max_flight"], len(rest) + len(sent))

        # Nondeterministic part: each sent copy picks a delay in 0..D, or is lost.
        choices = []
        for dst, m in sent:
            opts = [("d", k) for k in range(max_delay + 1)] + [("lost", None)]
            choices.append([(dst, m, o) for o in opts])
        # A granted car that has not entered yet may be held up for this step.
        granted = [i for i, c in enumerate(clients) if c.state(0) is LockState.GRANTED
                   and new_s[i] > w.s[i]]
        stall_sets = [()] + ([(i,) for i in granted] if w.stall_left > 0 else [])
        for combo in itertools.product(*choices) if choices else [()]:
            lost = sum(1 for _, _, o in combo if o[0] == "lost")
            if lost > w.loss_left:
                continue
            flight = rest + [(w.t_step + 1 + o[1], dst, m) for dst, m, o in combo
                             if o[0] == "d"]
            for held in stall_sets:
                s_next = [w.s[i] if i in held else new_s[i] for i in range(n_cars)]
                stack.append(World(w.t_step + 1, s_next, clients, flight,
                                   w.loss_left - lost, list(w.s), w.stall_left - len(held)))
    stats["seconds"] = round(time.time() - t0, 1)
    return stats


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--cars", type=int, default=2)
    ap.add_argument("--delay", type=int, default=1, help="max delay D in steps (0.1 s each)")
    ap.add_argument("--loss", type=int, default=1, help="loss budget K over the whole run")
    ap.add_argument("--stalls", type=int, default=0, help="steps a granted car may be held up")
    ap.add_argument("--horizon", type=int, default=60)
    a = ap.parse_args(argv)
    stats = check(a.cars, a.delay, a.loss, a.horizon, stalls=a.stalls)
    print(f"OK: N={a.cars} D={a.delay} K={a.loss} S={a.stalls} horizon={a.horizon}: mutual exclusion and "
          f"bounded liveness hold in all {stats['states']} reachable states "
          f"({stats['complete_runs']} complete runs, <= {stats['max_flight']} messages in "
          f"flight, {stats['seconds']} s)")


if __name__ == "__main__":
    main()
