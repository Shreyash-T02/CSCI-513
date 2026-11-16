# Architecture: decentralized coordination with CBFs, leases and latency margins

Status: draft for team review. Owner of the concurrency layer: Shaili.
Related docs: [SCENARIO_SIM.md](SCENARIO_SIM.md), [SCENARIO_HIL.md](SCENARIO_HIL.md),
[INTERFACES.md](INTERFACES.md), [PLAN_STAGE1.md](PLAN_STAGE1.md).

## 1. What we are building

Connected cars must cross shared regions (a 4-way intersection, a merge, a single-lane
corridor) without colliding and without getting stuck. Each car runs three pieces:

| Piece | Question it answers | Owner |
|---|---|---|
| Transferable CBF safety filter | "Is this control input safe right now?" | CBF teammate |
| Decentralized lease lock (scheduler) | "Whose turn is it?" | Shaili (concurrency) |
| Latency-aware margin | "How much should I distrust a stale neighbor state?" | Shaili, with the CBF teammate |

The CBF reference is Bousias, Stamouli, Tsiamis, Pappas, *On transferring safety
certificates across dynamical systems* (arXiv 2602.03987).

- A barrier `b1` is designed on a simple abstract system Σ1 (a double integrator).
- It is transferred to the real car Σ2 through a projection `Π(x2)`, a simulation function
  `V(x1, x2)` and an interface `F`:

```
b2(x2) = b1(Π(x2)) − φ(V(Π(x2), x2))
u2* = argmin ‖u2 − u_nom‖²   s.t.   A(x2) u2 ≥ b(x2),  u2 ∈ U2
```

The paper handles **model mismatch** for **one agent**. It does not handle communication
delay, packet loss or multiple agents. Our contribution is that layer.

## 2. Design principles

1. **The CBF owns safety and the lock owns liveness.** Safety must never depend on the lock
   being correct. When the protocol is unsure (missing ACK, stale peer), the car stops
   before the region. It never enters on a guess.
2. **Every guarantee is conditional.** Each one holds under three assumptions:
   - every message is delayed by at most `Δ`
   - at most `k` consecutive messages on any link are lost
   - clocks agree to within `ε`

   Every claim in the report says "under (Δ, k, ε)".
3. **One shared, ROS-free core.** `coord_core/` is plain Python with no ROS imports. The
   fast sim, the ROS 2 nodes in Isaac and the real robot all run the same code.
4. **Honest decentralization.** Each car is its own process (or, in the fast sim, an
   isolated object) with its own clock view. Its only inputs are its own state and its own
   message inbox. Nothing that computes a control input may see another car's true state.
5. **Neighbors exchange abstract state only.** A car broadcasts `Π(x)`: position, velocity,
   acceleration bound and footprint radius, in the world frame. That is all a neighbor's
   Σ1-level barrier needs, so a JetAcker and a MentorPi can coordinate without knowing each
   other's dynamics.

## 3. Per-car pipeline (the same in every environment)

```
                 ┌──────────────────────── one car (one process) ─────────────────────────┐
own state ──────►│ StateSource ──► StateBroadcaster ──────────────────────────────► outbox  │──► Channel
(sim truth|SLAM) │      │                                                                  │   (emulated or
                 │      ▼                                                                  │    real Wi-Fi)
       inbox ───►│ PeerTable ──► LockClient ──► NominalController ──► cbf_filter ──► Actuator│──► cmd
                 │ (age τ, dead-   (lease state   (path follow,      (CBF QP +     adapter   │
                 │  reckon, r(τ),   machine;       speed profile)     stop line +           │
                 │  UNKNOWN>τ_max)  stop_line on                      per-peer margin)       │
                 │                  unless GRANTED)                                          │
                 └─────────────────────────────────────────────────────────────────────────┘
```

| Component | File (planned) | Responsibility |
|---|---|---|
| `StateSource` | env-specific adapter | Gives the car its own state `x2` (sim ground truth, or SLAM pose plus odometry on the JetAuto) |
| `StateBroadcaster` | `coord_core/messages.py` | Publishes `CarState(Π(x2), stamp, seq)` at `state_rate_hz` |
| `PeerTable` | `coord_core/peer_table.py` | Keeps the latest state per peer and its age `τ = t_now − stamp + ε`. Dead-reckons to `t_now`, computes `r(τ)`, and marks a peer `UNKNOWN` when `τ > tau_max` |
| `LockClient` | `coord_core/lock/protocol.py` | Runs the lease protocol and outputs `stop_line` (on/off) and lock status |
| `NominalController` | `coord_core/nominal.py` | Tracks the lane path at the desired speed. Knows nothing about safety |
| `cbf_filter` | `coord_core/cbf_api.py` (CBF teammate) | Minimally corrects `u_nom`. Returns `(u_safe, status)` |
| Actuator adapter | env-specific | Converts `u_safe` to Isaac Ackermann commands or JetAuto `/controller/cmd_vel` (Twist) commands |

The interface of `cbf_filter` is fixed in [INTERFACES.md](INTERFACES.md). It is the only
point where concurrency code and CBF code meet.

## 4. The lock: a replicated decision, not a shared queue

No shared FIFO exists. Each car holds its own replica of "who goes next", built from
delayed and lossy messages. The protocol is **Ricart–Agrawala mutual exclusion with leases
and fencing**.

### 4.1 Regions

- **Stage 1:** each intersection, merge zone or corridor is **one lock**. That is simple and
  costs some throughput.
- **Later:** split the intersection into conflict zones. A car acquires every zone its path
  needs in a fixed global order (by zone id), so no cycle of waits can form. This is the
  dining-philosophers fix.

### 4.2 Messages

| Message | Fields | Sent when |
|---|---|---|
| `STATE` | `Π(x)`, stamp, seq | periodically, always |
| `REQUEST` | region, car_id, epoch, eta_enter, eta_exit | approaching a region; re-sent every `request_period` until granted |
| `ACK` | region, from_id, to_id, epoch (echoes the request) | the receiver lets the requester go first |
| `RELEASE` | region, car_id, epoch | the car has fully left the region |

### 4.3 Ordering rule (no voting, no leader)

Every car computes the same priority locally:

```
priority(i) = (eta_enter_i, car_id_i)      # lower tuple goes first
```

`eta_enter` is **frozen at the first REQUEST** of an epoch. This is FIFO by arrival, and it
is what makes waiting bounded. If ETAs could be updated, a car could be overtaken forever.

### 4.4 State machine (per car, per region)

```
          approach horizon reached
  IDLE ─────────────────────────────► REQUESTING ──(REQUEST sent)──► WAITING_ACKS
   ▲                                                                    │
   │                                         ACK from every known       │  missing ACK or an
   │                                         contender, epoch current   │  UNKNOWN contender:
   │                                                                    ▼  keep stop_line ON
 RELEASED ◄──(left region; send RELEASE)── INSIDE ◄──(crossed line)── GRANTED (lease until
                                                                       eta_exit + lease_slack)
```

Receiver rule when car `j` gets `REQUEST` from car `i`:

- If `j` is IDLE, or `j` is contending and `priority(i) < priority(j)`: send `ACK` now.
- If `j` is GRANTED or INSIDE, or `j` has priority: **defer** the ACK until `j` sends its
  RELEASE.
- Drop any message whose `epoch` is older than the highest epoch seen from that sender for
  that region (**fencing**).

The stop line stays ON (the CBF barrier is active) in every state except GRANTED and
INSIDE.

### 4.5 Failure handling

| Situation | Behavior | Why it is safe |
|---|---|---|
| ACK lost | Re-send REQUEST. No entry until every ACK arrives | Costs liveness, not safety |
| Contender goes stale (`τ > tau_max`) | Treat it as holding the lock, so do not enter | Fail-safe stop at the line |
| Lease expires while the holder is still inside | Others may approach but may not enter while the holder's last-known position is inside the region | Avoids two physical occupants |
| Delayed old GRANT or ACK arrives late | Rejected by the epoch check | Prevents two holders |
| Everything fails | CBF still enforces pairwise gaps | Safety does not depend on the lock |

### 4.6 Properties to claim, all under (Δ, k, ε)

- **Mutual exclusion:** at most one car is GRANTED or INSIDE per region.
- **Deadlock freedom:** some contender is eventually GRANTED.
- **Bounded waiting:** a car waits for at most the cars with earlier `(eta, id)`.

We check these three ways:

- randomized tests in the fast sim
- a **UPPAAL timed-automata model** with message delay up to Δ and up to k drops
  (`verification/uppaal/`)
- a written proof sketch in the report

## 5. Latency margin

For a peer message with age `τ = t_now − t_stamp + ε`:

- **Hold last state:** the peer can be anywhere within `v·τ + ½·a_max·τ²` of its reported
  position.
- **Dead-reckon** (extrapolate with the reported velocity, which is our default): the
  uncertainty radius shrinks to `r(τ) = ½·a_max·τ²`.
- The required gap to peer `j` becomes `d_min + r(τ_j)`. This is passed to `cbf_filter`
  every cycle.
- Our own actuation and compute delay is handled by predicting our own state forward by
  `t_act` before the filter runs.
- Past `tau_max`, the peer is `UNKNOWN`: the car fail-safe stops before the region.
- Below `tau_max`, the inflated margin keeps the car safe. Above it, the car is still safe
  but throughput drops. That is the graceful degradation curve we plot.

Open question for the CBF teammate: should `r(τ)` be folded into `b1` (we inflate `d_min`
per peer, which is our default), or expressed as an extra `φ(V)`-like term in their
transfer? We need to show that the delay-induced error fits whichever form they use.

## 6. Concurrency inside one car (ROS 2)

- `MultiThreadedExecutor` with two callback groups:
  - `control_group` (`MutuallyExclusiveCallbackGroup`): the control timer at
    `control_rate_hz`
  - `comm_group` (`MutuallyExclusiveCallbackGroup`): inbox subscriptions, the
    request-resend timer and the state-broadcast timer
- The `PeerTable` and `LockClient` are shared between the groups behind one
  `threading.Lock`.
- Callbacks hold the lock only to copy or update, never during the QP solve. The control
  callback takes a **snapshot** (peers, lock status) under the lock, releases it, then runs
  `cbf_filter`.
- This way a burst of messages cannot delay the control loop, and the QP never sees a
  half-updated peer table.

## 7. Two kinds of parallelism

| Kind | Purpose | Mechanism |
|---|---|---|
| Experiment-level | Thousands of Monte Carlo runs for statistically meaningful plots | `multiprocessing.Pool` over the parameter grid in `fastsim/`, one run per worker, seeded and logged to Parquet |
| Runtime | Honest decentralization in ROS 2 and on hardware | One OS process per car, each in its own namespace |

The Isaac Sim GPU is not used for sweeps. Isaac is for scenario validation, visualization
and the demo.

## 8. Environments

| Environment | Clock | Network | Where cars run | Doc |
|---|---|---|---|---|
| `fastsim` (headless) | simulated, discrete steps | `Channel` (seeded delay and Gilbert–Elliott loss) | Agent objects in one process per run | [SCENARIO_SIM.md](SCENARIO_SIM.md) |
| Isaac Sim, N cars | `use_sim_time` (sim clock) | `netem_relay` node, same `Channel` code | One `coord_agent` process per car | [SCENARIO_SIM.md](SCENARIO_SIM.md) |
| HIL: JetAuto (mecanum) plus ghosts | wall clock, chrony-synced | real Wi-Fi (plus `tc netem`) for real↔ghost; `netem_relay` replaying measured traces for ghost↔ghost | car0 on the Jetson; ghosts on the desktop | [SCENARIO_HIL.md](SCENARIO_HIL.md) |

## 9. Repository layout

```
coord_core/          ROS-free shared core
  messages.py        CarState, LockMsg dataclasses + (de)serialization
  peer_table.py      ages, dead reckoning, r(τ), UNKNOWN marking
  margin.py          r(τ) and own-state forward prediction
  nominal.py         path-following nominal controller
  cbf_api.py         cbf_filter contract + stub (CBF teammate replaces the body)
  config.py          loads config/params.yaml
  lock/
    regions.py       region geometry, approach horizon, inside test
    ordering.py      priority rule
    protocol.py      LockClient state machine
fastsim/             headless simulator and sweeps
  channel.py         delay distributions, Gilbert–Elliott loss, trace replay
  dynamics.py        path double integrator (Stage 1); Stage 2 model per vehicle.drive
  agent.py           wires coord_core into one simulated car
  world.py           steps agents, delivers messages, logs ground truth
  scenarios/         intersection_4.yaml, corridor_2.yaml, merge_2.yaml
  metrics.py         safety, liveness and throughput metrics from a run log
  run_sweep.py       parameter grid → multiprocessing → results.parquet
ros2_ws/src/
  coord_msgs/        CarState.msg, LockMsg.msg
  coord_agent/       per-car node wrapping coord_core
  netem_relay/       outbox → delay/loss → inbox relay
  hil_bridge/        real↔ghost link, twin mirror
  coord_bringup/     launch files for the sim and HIL scenarios
  isaac_scenes/      Isaac scripts: spawn N JetAckers, roads, regions
config/params.yaml   the one shared parameter file
verification/uppaal/ timed-automata model of the lock protocol
tests/               pytest
docs/                these documents
```

## 10. Timeline

| Stage | Dates | Deliverable |
|---|---|---|
| 0 | Oct 7–12 | These docs; `params.yaml`; message definitions; `cbf_api` stub with a simple CBF so nobody is blocked; agree the `cbf_filter` signature with the CBF teammate |
| 1 | Oct 8–19 (M2) | `coord_core` (lock, peer table, margin) + `fastsim` with channel, baselines and scenarios + tests. See [PLAN_STAGE1.md](PLAN_STAGE1.md) |
| 2 | Oct 20–Nov 2 | Full sweeps and plots; Stage 2 vehicle model (holonomic for mecanum, bicycle for Ackermann); ROS 2 `coord_agent` + `netem_relay` + Isaac N-car scene; UPPAAL model |
| 3 | Nov 3–23 | HIL: `hw_adapter`, chrony, frame calibration, `tc netem`, measured latency traces, ghost runs |
| 4 | Nov 24–Dec 1 | Final experiments, figures, report |
