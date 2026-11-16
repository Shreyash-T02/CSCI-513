# Stage 1 implementation plan: `coord_core` + `fastsim` (target: M2, Oct 19)

**Status: awaiting approval. No code is written until this is approved.**

## Goal

By Oct 19, have:

- a ROS-free lock protocol, peer table and latency margin
- a deterministic headless simulator with a delay/loss channel, three scenarios and four
  controller variants
- tests showing:
  - `cbf_only` deadlocks at a symmetric intersection
  - `cbf_no_margin` violates the barrier under delay
  - `full` neither collides nor deadlocks below `tau_max`

## Scope

**In scope:**

- Python ≥ 3.10, with `numpy`, `pyyaml`, `pandas` + `pyarrow`, `matplotlib` and `pytest`
- Stage 1 dynamics: a **double integrator along each car's path** (state `s`, `ṡ`; input
  accel), with 2-D positions computed from the path polyline. This resolves the 1-D vs 2-D
  question: the geometry is 2-D and the dynamics are simple. A kinematic bicycle comes in
  Stage 2.
- A **stub CBF** (closed form) behind the agreed `cbf_filter` signature

**Out of scope for Stage 1:** ROS 2, Isaac, hardware, UPPAAL, multi-zone locks, the
full-scale sweep (only a small smoke sweep).

## Tasks

Each task follows the same loop: write the test first, implement, run `pytest`, commit.

### T1. Project skeleton and config (0.5 day)

- **Files:**
  - `pyproject.toml` (packages `coord_core`, `fastsim`)
  - `config/params.yaml` (keys from [INTERFACES.md §4](INTERFACES.md))
  - `coord_core/config.py`: `Params` frozen dataclass and `load_params(path, overrides)`
- **Test:** loading the default file works; an override changes one value; an unknown key
  raises an error.

### T2. Messages (0.5 day)

- **File:** `coord_core/messages.py` with `CarState` and `LockMsg` (frozen dataclasses,
  `LockKind` enum) and `to_dict`/`from_dict`.
- **Test:** round-trip; `ACK` requires `to_id ≥ 0`; `REQUEST` requires both ETAs.

### T3. Margin and PeerTable (1 day)

- **Files:**
  - `coord_core/margin.py`:
    - `r_tau(tau, a_max, v_rel=None, dead_reckon=True)`
    - `predict_own(ego, u, t_act)`
  - `coord_core/peer_table.py`:
    - `PeerTable.update(CarState, t_recv)`, which drops `seq` values that are not newer
    - `PeerTable.views(t_now, params) -> list[PeerView]`, which dead-reckons, computes `τ`
      including `ε`, `margin` and `known`
    - `PeerTable.contenders(region, t_now)`
- **Tests:**
  - `r_tau(0) == 0`; values are monotone in `τ`
  - a dead-reckoned position matches the analytic constant-velocity value
  - an out-of-order `seq` is ignored
  - a peer goes `known=False` exactly past `tau_max`

### T4. Regions and ordering (0.5 day)

- **Files:**
  - `coord_core/lock/regions.py`: `Region(id, intervals: {path_id: (s_enter, s_exit)},
    stop_offset)`, `in_approach(path_id, s)`, `inside(path_id, s)`, `s_stop(path_id)`
  - `coord_core/lock/ordering.py`: `priority(eta_enter, car_id)`
- **Test:** geometry edge cases; ties broken by id.

### T5. Lock protocol: the core concurrency piece (2.5 days)

- **File:** `coord_core/lock/protocol.py`, class `LockClient(car_id, regions, params)`.
  - Pure and side-effect-free: `step(t, own_path_s, own_eta, peer_views, inbox_lock_msgs)
    -> (stop_line | None, outbox_lock_msgs, status)`
  - States: `IDLE, REQUESTING, WAITING_ACKS, GRANTED, INSIDE, RELEASED`
  - Implements [ARCHITECTURE.md §4](ARCHITECTURE.md):
    - ETA frozen per epoch
    - deferred ACKs
    - epoch fencing
    - lease expiry, without freeing the region while the holder's last-known position is
      inside it
    - fail-safe when a contender is UNKNOWN
    - REQUEST resend every `request_period`
- **Unit tests (deterministic, scripted message sequences):**
  1. With no contender, a car is granted after its own REQUEST (no ACKs needed).
  2. Two cars with different ETAs: the earlier one is granted, and the later one waits
     until RELEASE.
  3. Equal ETAs: the lower id goes first.
  4. A lost ACK leads to a resend, and the car never enters without the ACK.
  5. A stale ACK (old epoch) arriving after a new epoch is rejected.
  6. A contender goes UNKNOWN, so the waiting car stays at the stop line.
  7. The holder's lease expires while it is still inside, so the other car is not granted.
- **Property test (randomized, about 2,000 seeds):** 2–6 `LockClient`s exchange messages
  over a fastsim `Channel` with random delay and loss, with positions advanced by a
  trivial "move when granted" model. Assert:
  - never two clients GRANTED or INSIDE for the same region at once
  - every client eventually finishes when losses are bounded by `k`
  - waits are bounded by the number of higher-priority cars × (crossing time + Δ)

### T6. Channel (1 day)

- **File:** `fastsim/channel.py` with:
  - `Channel(rng, link_models)`
  - `send(msg, src, dst_or_broadcast, t)`
  - `deliver(t) -> dict[car_id, list[msg]]`
  - delay models `const`, `uniform`, `lognormal(p50, p95)`, `trace`
  - loss models `bernoulli` and `gilbert_elliott`
- **Tests:**
  - same seed gives the same delivery sequence
  - the empirical lognormal p50/p95 is within 5% of the target over 1e5 samples
  - the GE stationary loss rate matches the analytic value
  - broadcast fan-out draws an independent sample per receiver

### T7. Stub CBF and nominal controller (1 day)

- **Files:**
  - `coord_core/cbf_api.py`: contract types plus the stub `cbf_filter`.
    - **Peer constraint:** for each known peer, a closed-form pairwise CBF on the
      projected gap, `h = ‖p − p_j‖ − (radius + radius_j + d_min + margin_j)`, with
      braking distance. The constraint is linearised along the path direction.
    - **Stop-line constraint:** `h = s_stop − s − v²/(2·a_brake)`.
    - The filter applies the most restrictive acceleration bound. It falls back to
      `−a_brake` and `INFEASIBLE_FALLBACK` when the bounds conflict.
    - An UNKNOWN peer is handled with the worst-case margin `v_max·tau_max + r_tau(tau_max)`.
  - `coord_core/nominal.py`: proportional speed tracking to `v_des`.
- **Tests:**
  - with no peers and no stop line, `u_nom` passes through (`OK`)
  - from `v_max` at the approach horizon, the car stops before `s_stop` (integrate a
    double integrator)
  - a pair approaching head-on keeps `h ≥ 0`

### T8. Agent, world and scenarios (1.5 days)

- **Files:**
  - `fastsim/agent.py`: `Agent(car_id, path, variant, params)` with
    `step(t, own_state, inbox) -> (u, outbox, diag)`. It wires PeerTable → LockClient →
    nominal → cbf_filter. Variants switch pieces off (`cbf_only`: no lock, so stop line
    always `None`; `cbf_no_margin`: margin forced to 0; `fifo_only`: `cbf_filter`
    bypassed, but the stop line is still respected via a hard stop at `s_stop`).
  - `fastsim/dynamics.py`: path double integrator with acceleration and speed limits.
  - `fastsim/world.py`: the loop from [SCENARIO_SIM.md §A.1](SCENARIO_SIM.md), seeded
    agent order, and `--async` phase jitter.
  - `fastsim/scenarios/{intersection_4,corridor_2,merge_2}.yaml` plus a loader.
- **Tests:**
  - **Isolation:** `Agent` has no attribute referencing `World` or other agents, and
    `step` receives only `own_state` and `inbox` (checked by signature and attribute
    scan).
  - **Determinism:** the same seed gives an identical trajectory log hash.

### T9. Metrics and single-run CLI (1 day)

- **Files:**
  - `fastsim/metrics.py`: computes every metric in [SCENARIO_SIM.md §A.5](SCENARIO_SIM.md)
    from the ground-truth log
  - `fastsim/run.py`: `python -m fastsim.run --scenario intersection_4 --variant full
    --delay lognormal:0.04,0.12 --loss ge:0.02,0.3 --seed 3 --plot`
- **Tests:** metrics on hand-built logs (a known collision, a known deadlock, a clean run).

### T10. Acceptance scenarios: the M2 evidence (1 day)

`tests/test_acceptance.py` checks each case over 20 seeds:

| Case | Expected |
|---|---|
| `intersection_4`, symmetric arrivals, `cbf_only`, no delay | `deadlock == True` in ≥ 90% of seeds |
| same scenario, `full`, no delay | 0 collisions, 0 deadlocks, 0 mutex violations |
| `intersection_4`, `full`, delay p95 = 0.6·`tau_max`, GE loss 2% | 0 collisions, 0 deadlocks |
| `intersection_4`, `cbf_no_margin`, delay p95 = 0.6·`tau_max` | `violations > 0` in some seeds |
| `intersection_4`, `full`, delay p95 > `tau_max` | 0 collisions, `fail_safe_stops > 0` (degrades, stays safe) |
| `corridor_2` and `merge_2`, `full` | 0 collisions, 0 deadlocks |

If a "should fail" baseline does not fail, we tune the scenario, not the claim. We then
write down why.

### T11. Smoke sweep (0.5 day)

- **File:** `fastsim/run_sweep.py`: grid → `multiprocessing.Pool` → `results.parquet` plus
  `sweep.yaml` (grid and git SHA). `fastsim/replay.py` replays one row.
- **Smoke grid:** 4 variants × 3 delays × 2 losses × 10 seeds on `intersection_4`, run
  locally. Produce one plot of `min_h` and one of `time_to_clear` versus delay.

## Schedule

| Dates | Tasks |
|---|---|
| Oct 8–9 | T1, T2, T3, T4 |
| Oct 10–13 | T5 (protocol + property test) |
| Oct 13–14 | T6, T7 |
| Oct 15–16 | T8, T9 |
| Oct 17–18 | T10, T11 |
| Oct 19 | M2: demo of the acceptance tests and the smoke plots |

## Dependencies and risks

| Item | Risk | Mitigation |
|---|---|---|
| CBF teammate's real filter | Their signature or semantics differ | Agree the `cbf_filter` contract this week. The stub keeps us unblocked, and swapping it in is a one-file change |
| Protocol subtleties (membership, a car not yet heard of) | A car arrives unseen and enters | Assumption: a car broadcasts STATE for at least `Δ + request_period` before reaching the approach horizon. The property test exercises late joiners |
| The deadlock baseline does not show up | The stub CBF breaks symmetry by accident | Use exactly symmetric arrival times and identical parameters, and turn off random agent order for that test |
| Time | 11 tasks in 12 days | T11 and `--async` mode can slip to Stage 2 without hurting M2 |

## Definition of done (M2)

- `pytest` is green: unit, property and acceptance tests.
- `python -m fastsim.run ... --plot` shows the four variants on `intersection_4`.
- A smoke sweep Parquet file and two plots exist.
- A README section explains how to run all of the above.
