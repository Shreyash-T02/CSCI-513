"""Randomized property test for the lock protocol (PLAN_STAGE1 T5).

2-6 LockClients exchange REQUEST/ACK/RELEASE and CarState over a seeded fastsim Channel
with random delay and loss. Each car only knows what its own inbox told it. Positions
follow a trivial model: drive at constant speed, but never past the stop line without
holding the lock. Set COORD_PROPERTY_SEEDS=2000 for the full run.
"""

import os

import numpy as np
import pytest

from coord_core.config import load_params
from coord_core.lock.ordering import priority
from coord_core.lock.protocol import HOLDING, LockClient, LockState
from coord_core.lock.regions import Region
from coord_core.messages import CarState, LockMsg
from coord_core.peer_table import PeerTable
from fastsim.channel import Channel

P = load_params()
SEEDS = int(os.environ.get("COORD_PROPERTY_SEEDS", "300"))
DT = 0.05
SPEED = 0.5
RADIUS = 0.2
S_ENTER, S_EXIT = 5.0, 7.0
T_END = 90.0


def simulate(seed):
    rng = np.random.default_rng(seed)
    n = int(rng.integers(2, 7))
    region = Region(0, {i: (S_ENTER, S_EXIT) for i in range(n)}, stop_offset=0.3)
    delay = f"lognormal:{rng.uniform(0.01, 0.08):.3f},{rng.uniform(0.1, 0.3):.3f}"
    loss = rng.choice([f"bernoulli:{rng.uniform(0.0, 0.2):.3f}",
                       f"ge:{rng.uniform(0.01, 0.05):.3f},{rng.uniform(0.3, 0.6):.3f}"])
    ch = Channel(rng, range(n), delay=delay, loss=loss)

    s = rng.uniform(0.0, 1.5, size=n)
    clients = [LockClient(i, [region], P) for i in range(n)]
    tables = [PeerTable(i) for i in range(n)]
    seq = [0] * n
    waited = np.zeros(n)
    finished = [False] * n

    def eta(i):
        return lambda r: (t + max(S_ENTER - s[i], 0.0) / SPEED,
                          t + max(S_EXIT + RADIUS - s[i], 0.0) / SPEED)

    t = 0.0
    while t < T_END:
        inbox = ch.deliver(t)
        order = rng.permutation(n)
        for i in order:
            lock_msgs = []
            for m in inbox.get(i, []):
                if isinstance(m, CarState):
                    tables[i].update(m, t)
                else:
                    lock_msgs.append(m)
            peers = tables[i].views(t, P)
            stop, out, _ = clients[i].step(t, i, s[i], RADIUS, eta(i), peers, lock_msgs)
            for m in out:
                ch.send(m, i, m.to_id, t)
            seq[i] += 1
            ch.send(CarState(i, seq[i], t, (s[i], float(i)), (SPEED, 0.0), 1.0, RADIUS,
                             0.0, i, float(s[i])), i, -1, t)
            target = s[i] + SPEED * DT
            if stop is not None:
                target = min(target, stop.s_stop)
            if target == s[i] and not finished[i]:
                waited[i] += DT
            s[i] = target

        holders = [i for i in range(n) if clients[i].state(0) in HOLDING]
        assert len(holders) <= 1, f"seed {seed}: two holders {holders} at t={t:.2f}"
        inside = [i for i in range(n) if region.inside(i, s[i], RADIUS)]
        assert len(inside) <= 1, f"seed {seed}: two cars inside {inside} at t={t:.2f}"
        for i in range(n):
            finished[i] = finished[i] or region.passed(i, s[i], RADIUS)
        if all(finished) and all(c.state(0) is LockState.RELEASED for c in clients):
            break
        t += DT
    return n, clients, finished, waited


@pytest.mark.parametrize("seed", range(SEEDS))
def test_mutual_exclusion_liveness_and_bounded_wait(seed):
    n, clients, finished, waited = simulate(seed)
    assert all(finished), f"seed {seed}: not everyone crossed: {finished}"
    assert all(c.state(0) is LockState.RELEASED for c in clients)

    crossing = (S_EXIT + 2 * RADIUS - (S_ENTER - 0.3)) / SPEED
    prio = {c.car_id: priority(c.locks[0].eta_enter, c.car_id) for c in clients}
    for c in clients:
        ahead = sum(1 for o in clients if prio[o.car_id] < prio[c.car_id])
        bound = ahead * (crossing + 2.0) + 3.0
        assert waited[c.car_id] <= bound, (
            f"seed {seed}: car {c.car_id} waited {waited[c.car_id]:.1f}s > {bound:.1f}s")
