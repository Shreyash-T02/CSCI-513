"""World-level checks: honest decentralization and seeded determinism (PLAN_STAGE1 T8)."""

import hashlib
import inspect

import numpy as np

from coord_core.config import load_params
from fastsim.agent import Agent
from fastsim.scenarios import load_scenario
from fastsim.world import World, run_once

P = load_params()


def test_agent_step_only_receives_own_state_and_inbox():
    params = list(inspect.signature(Agent.step).parameters)
    assert params == ["self", "t", "own", "inbox"]


def test_agent_holds_no_reference_to_world_or_other_agents():
    world = World(load_scenario("intersection_4"), P, seed=0)
    world.run()
    forbidden = (World, Agent, type(next(iter(world.bodies.values()))))
    for agent in world.agents.values():
        seen = set()
        stack = [vars(agent)]
        while stack:
            obj = stack.pop()
            if id(obj) in seen:
                continue
            seen.add(id(obj))
            values = obj.values() if isinstance(obj, dict) else (
                obj if isinstance(obj, (list, tuple, set)) else
                vars(obj).values() if hasattr(obj, "__dict__") else [])
            for v in values:
                assert not isinstance(v, forbidden) or v is agent, \
                    f"agent {agent.car_id} reaches a {type(v).__name__}"
                if isinstance(v, (dict, list, tuple, set)) or (
                        hasattr(v, "__dict__") and not isinstance(v, type)):
                    stack.append(v)


def trajectory_hash(seed, async_mode=False):
    log = run_once(load_scenario("intersection_4"), P, variant="full", seed=seed,
                   delay="lognormal:0.04,0.12", loss="ge:0.02,0.3", async_mode=async_mode)
    data = np.array([log.rows["s"], log.rows["v"]]).tobytes()
    return hashlib.sha256(data).hexdigest()


def test_same_seed_same_trajectory():
    assert trajectory_hash(5) == trajectory_hash(5)
    assert trajectory_hash(5) != trajectory_hash(6)


def test_async_mode_is_deterministic_and_different():
    assert trajectory_hash(5, async_mode=True) == trajectory_hash(5, async_mode=True)
    assert trajectory_hash(5, async_mode=True) != trajectory_hash(5)


def test_scenarios_load_with_regions_on_every_path():
    for name in ("intersection_4", "corridor_2", "merge_2", "intersection_N"):
        scen = load_scenario(name)
        for car in scen.cars:
            assert scen.regions[0].crosses(car.path), (name, car.id)
            s_in, s_out = scen.regions[0].intervals[car.path]
            assert car.s0 < s_in < s_out < scen.paths[car.path].length
