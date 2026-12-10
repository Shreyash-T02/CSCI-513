"""Emulated network between cars (SCENARIO_SIM.md §A.2).

Every directed link i->j has its own delay sampler and loss model. Broadcasts expand into
one delivery per receiver, each with an independent draw. Deliveries sit in a heap keyed
by (t_deliver, seq), so reordering falls out naturally when delays differ.

Spec strings, as used on the command line:
    delay:  const:0.05 | uniform:0.02,0.08 | lognormal:0.04,0.12 (p50,p95) | trace:file.txt
    loss:   none | bernoulli:0.05 | ge:0.02,0.3 (p good->bad, r bad->good; loss 0 / 1)
            | ge:p,r,loss_good,loss_bad | trace:file.txt (one 0/1 per message)
            any of these may end in +outage:t0,dur: every message sent in [t0, t0+dur)
            is lost on every link (dur = inf for a blackout that never ends)
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field
from typing import Any, Callable, Iterable

import numpy as np

Z95 = 1.6448536269514722


# -- delay models ----------------------------------------------------------------------

class ConstDelay:
    def __init__(self, d: float):
        self.d = d

    def sample(self, rng: np.random.Generator) -> float:
        return self.d


class UniformDelay:
    def __init__(self, a: float, b: float):
        self.a, self.b = a, b

    def sample(self, rng: np.random.Generator) -> float:
        return float(rng.uniform(self.a, self.b))


class LognormalDelay:
    """Parameterized by its median and 95th percentile."""

    def __init__(self, p50: float, p95: float):
        self.mu = math.log(p50)
        self.sigma = (math.log(p95) - math.log(p50)) / Z95

    def sample(self, rng: np.random.Generator) -> float:
        return float(rng.lognormal(self.mu, self.sigma))


class TraceDelay:
    """Replays a measured delay sequence, cycling; each link starts at its own offset."""

    def __init__(self, values: list[float], offset: int = 0):
        self.values, self.i = values, offset

    def sample(self, rng: np.random.Generator) -> float:
        v = self.values[self.i % len(self.values)]
        self.i += 1
        return v


# -- loss models -----------------------------------------------------------------------

class NoLoss:
    def drop(self, rng: np.random.Generator) -> bool:
        return False


class BernoulliLoss:
    def __init__(self, p: float):
        self.p = p

    def drop(self, rng: np.random.Generator) -> bool:
        return bool(rng.random() < self.p)


class GilbertElliottLoss:
    """Two-state Markov chain advanced once per message on the link."""

    def __init__(self, p_gb: float, p_bg: float, loss_good: float = 0.0,
                 loss_bad: float = 1.0):
        self.p_gb, self.p_bg = p_gb, p_bg
        self.loss_good, self.loss_bad = loss_good, loss_bad
        self.bad = False

    @property
    def stationary_loss(self) -> float:
        pi_bad = self.p_gb / (self.p_gb + self.p_bg)
        return (1 - pi_bad) * self.loss_good + pi_bad * self.loss_bad

    def drop(self, rng: np.random.Generator) -> bool:
        if self.bad:
            self.bad = not (rng.random() < self.p_bg)
        else:
            self.bad = bool(rng.random() < self.p_gb)
        return bool(rng.random() < (self.loss_bad if self.bad else self.loss_good))


class TraceLoss:
    def __init__(self, values: list[int], offset: int = 0):
        self.values, self.i = values, offset

    def drop(self, rng: np.random.Generator) -> bool:
        v = self.values[self.i % len(self.values)]
        self.i += 1
        return bool(v)


def _read_trace(path: str) -> list[float]:
    with open(path) as f:
        return [float(x) for x in f.read().split()]


def parse_delay(spec: str) -> Callable[[int], Any]:
    """Return a factory link_index -> delay model, so each link gets its own state."""
    kind, _, args = spec.partition(":")
    nums = [float(x) for x in args.split(",")] if args and kind != "trace" else []
    if kind == "const":
        return lambda i: ConstDelay(*nums)
    if kind == "uniform":
        return lambda i: UniformDelay(*nums)
    if kind == "lognormal":
        return lambda i: LognormalDelay(*nums)
    if kind == "trace":
        values = _read_trace(args)
        return lambda i: TraceDelay(values, offset=i * 7919)
    raise ValueError(f"unknown delay spec {spec!r}")


def parse_loss(spec: str) -> Callable[[int], Any]:
    kind, _, args = spec.partition(":")
    nums = [float(x) for x in args.split(",")] if args and kind != "trace" else []
    if kind in ("none", ""):
        return lambda i: NoLoss()
    if kind == "bernoulli":
        return lambda i: BernoulliLoss(*nums)
    if kind == "ge":
        return lambda i: GilbertElliottLoss(*nums)
    if kind == "trace":
        values = [int(v) for v in _read_trace(args)]
        return lambda i: TraceLoss(values, offset=i * 7919)
    raise ValueError(f"unknown loss spec {spec!r}")


# -- channel ---------------------------------------------------------------------------

@dataclass
class ChannelStats:
    sent: int = 0
    dropped: int = 0
    delivered: int = 0
    delays: list[float] = field(default_factory=list)


class Channel:
    def __init__(self, rng: np.random.Generator, car_ids: Iterable[int],
                 delay: str = "const:0", loss: str = "none"):
        self.rng = rng
        self.car_ids = sorted(car_ids)
        loss, _, outage = loss.partition("+outage:")
        self.outage: tuple[float, float] | None = None
        if outage:
            t0, dur = (float(x) for x in outage.split(","))
            self.outage = (t0, t0 + dur)
        delay_factory, loss_factory = parse_delay(delay), parse_loss(loss)
        self.links = {}
        for k, (i, j) in enumerate((i, j) for i in self.car_ids for j in self.car_ids
                                   if i != j):
            self.links[(i, j)] = (delay_factory(k), loss_factory(k))
        self._heap: list[tuple[float, int, int, Any]] = []
        self._seq = 0
        self.stats = ChannelStats()

    def send(self, msg: Any, src: int, dst: int, t: float) -> None:
        """Send `msg` from `src` at time `t`; `dst` < 0 broadcasts to every other car."""
        targets = [j for j in self.car_ids if j != src] if dst < 0 else [dst]
        for j in targets:
            delay_model, loss_model = self.links[(src, j)]
            self.stats.sent += 1
            delay = delay_model.sample(self.rng)
            blacked_out = self.outage is not None and self.outage[0] <= t < self.outage[1]
            if loss_model.drop(self.rng) or blacked_out:
                self.stats.dropped += 1
                continue
            heapq.heappush(self._heap, (t + delay, self._seq, j, msg))
            self._seq += 1
            self.stats.delays.append(delay)

    def deliver(self, t: float) -> dict[int, list[Any]]:
        """Pop every message due by `t`, grouped by receiver, in delivery order."""
        out: dict[int, list[Any]] = {}
        while self._heap and self._heap[0][0] <= t + 1e-12:
            _, _, j, msg = heapq.heappop(self._heap)
            out.setdefault(j, []).append(msg)
            self.stats.delivered += 1
        return out

    def pending(self) -> int:
        return len(self._heap)
