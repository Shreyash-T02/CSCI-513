"""The fastsim world loop (SCENARIO_SIM.md §A.1).

    for each step k (t = k dt):
        1. channel.deliver(t)               -> due messages into each agent's inbox
        2. for each agent i (order shuffled by seed):
             agent.step(t, own true state, inbox_i) -> (u_i, outbox_i)
             outbox_i -> channel.send(...)
        3. integrate every car's dynamics with u_i
        4. log ground truth and agent diagnostics

One numpy Generator per run, split into child streams for the channel, the agent order
and the async phases, so a seed reproduces a run bit for bit. With `async_mode`, each
agent acts at its own phase offset in [0, dt), which breaks the lockstep alignment.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from coord_core.config import Params
from fastsim.agent import Agent, OwnState, actuation_delay_steps
from fastsim.channel import Channel
from fastsim.dynamics import CarBody
from fastsim.scenarios import Scenario


@dataclass
class RunLog:
    scenario: Scenario
    params: Params
    variant: str
    seed: int
    dt: float
    rows: dict[str, list] = field(default_factory=lambda: {k: [] for k in LOG_COLUMNS})
    channel: Any = None
    finished_at: dict[int, float] = field(default_factory=dict)

    def frame(self):
        import pandas as pd
        return pd.DataFrame(self.rows)


LOG_COLUMNS = ("t", "car", "path", "s", "v", "x", "y", "a", "active", "finished",
               "lock_state", "fail_safe", "cbf", "min_h_belief")


class World:
    def __init__(self, scenario: Scenario, params: Params, variant: str = "full",
                 seed: int = 0, delay: str = "const:0", loss: str = "none",
                 async_mode: bool = False):
        self.scenario = scenario
        self.params = params
        self.dt = params.dt
        root = np.random.default_rng(seed)
        ch_rng, self.order_rng, phase_rng = root.spawn(3)
        ids = [c.id for c in scenario.cars]
        self.channel = Channel(ch_rng, ids, delay=delay, loss=loss)
        self.bodies = {c.id: CarBody(c.id, scenario.paths[c.path], c.s0, c.v0,
                                     params.vehicle.radius) for c in scenario.cars}
        self.agents = {c.id: Agent(c.id, c.path, scenario.regions, params, variant, c.v_des)
                       for c in scenario.cars}
        self.phase = ({i: float(phase_rng.uniform(0.0, self.dt)) for i in ids}
                      if async_mode else {i: 0.0 for i in ids})
        self.log = RunLog(scenario, params, variant, seed, self.dt)
        self.log.channel = self.channel.stats
        self.inboxes: dict[int, list] = {i: [] for i in ids}
        # Actuation delay: a command issued at step k acts from step k + delay.
        delay = actuation_delay_steps(params)
        self.actuators = {i: deque([0.0] * delay) for i in ids}

    def own_state(self, car_id: int) -> OwnState:
        b = self.bodies[car_id]
        x, y = b.xy
        return OwnState(b.path.id, b.s, b.v, x, y, b.yaw, b.finished)

    def run(self) -> RunLog:
        n_steps = int(round(self.scenario.duration / self.dt))
        ids = sorted(self.bodies)
        for k in range(n_steps):
            t = k * self.dt
            order = list(self.order_rng.permutation(ids))
            order.sort(key=lambda i: self.phase[i])          # stable: phase, then shuffle
            accel: dict[int, float] = {}
            diags: dict[int, dict] = {}
            for i in order:
                t_i = t + self.phase[i]
                for dst, msgs in self.channel.deliver(t_i).items():
                    self.inboxes[dst].extend(msgs)
                inbox, self.inboxes[i] = self.inboxes[i], []
                u, outbox, diag = self.agents[i].step(t_i, self.own_state(i), inbox)
                for msg, dst in outbox:
                    self.channel.send(msg, i, dst, t_i)
                accel[i], diags[i] = u[0], diag

            self._record(t, accel, diags)
            v = self.params.vehicle
            for i in ids:
                body = self.bodies[i]
                self.actuators[i].append(accel[i])
                applied = self.actuators[i].popleft()
                if body.finished:
                    continue
                body.integrate(applied, self.dt, v.a_max, v.a_brake, v.v_max)
                if body.s >= body.path.length:
                    body.finished = True
                    self.log.finished_at[i] = t + self.dt
            if all(b.finished for b in self.bodies.values()):
                break
        return self.log

    def _record(self, t: float, accel: dict[int, float], diags: dict[int, dict]) -> None:
        rows = self.log.rows
        region0 = self.scenario.regions[0].id if self.scenario.regions else None
        for i, b in sorted(self.bodies.items()):
            x, y = b.xy
            lock = diags[i]["lock"]
            state = lock["regions"].get(region0, {}).get("state", "NONE")
            for key, val in (("t", t), ("car", i), ("path", b.path.id), ("s", b.s),
                             ("v", b.v), ("x", x), ("y", y), ("a", accel[i]),
                             ("active", not b.finished), ("finished", b.finished),
                             ("lock_state", state), ("fail_safe", lock["fail_safe"]),
                             ("cbf", diags[i]["cbf"]), ("min_h_belief", diags[i]["min_h"])):
                rows[key].append(val)


def run_once(scenario: Scenario, params: Params, **kw) -> RunLog:
    return World(scenario, params, **kw).run()
