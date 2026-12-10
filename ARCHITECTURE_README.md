# Architecture README: what is built so far

This is the onboarding guide for the team. It explains **what exists in the repo today**,
how the pieces fit together, and where to plug in your part. It complements the design
docs in [`docs/`](docs/). Those describe the full plan, including parts not built yet.
This file describes what actually runs.

- Status as of Nov 9, 2026: **Stage 1 is complete and the Stage 2 concurrency work is
  in.** That covers the ROS 2 layer, real-robot calibration from Nirmal's Nov 3 and Nov 8
  recordings, the full sweeps (including one on the measured Wi-Fi) and an exhaustive
  check of the lock. All tests pass, and the ROS 2 checks pass in Docker. Stage 2 work is
  on branch `stage2`; Nirmal's raw recordings are on `jetauto-recordings`.
- Results: [docs/RESULTS_STAGE2.md](docs/RESULTS_STAGE2.md). Robot numbers:
  [docs/HW_MEASUREMENTS.md](docs/HW_MEASUREMENTS.md).
- Where to start: [README.md](README.md) has the setup and run commands, and
  [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) has the full design rationale.

---

## 1. The project in one paragraph

Several connected cars must cross a shared region without colliding or getting stuck.
The regions are a 4-way intersection, a merge and a single-lane corridor. There is no
central controller. Each car decides alone, using only its own state and the messages it
receives, and those messages are **delayed and sometimes lost**. Each car runs three layers:

| Layer | Question it answers | Code | Owner |
|---|---|---|---|
| CBF safety filter | "Is this acceleration safe right now?" | `coord_core/cbf_api.py` (currently a stub) | CBF teammate |
| Decentralized lease lock | "Whose turn is it to enter the region?" | `coord_core/lock/` | Shaili |
| Latency-aware margin | "How far could a neighbor have moved since its last message?" | `coord_core/margin.py`, `coord_core/peer_table.py` | Shaili, with the CBF teammate |

The guiding rule: **the CBF owns safety, the lock owns liveness.** If the lock is unsure
(a missing ACK, or a neighbor that has gone silent), the car stops at the line. It never
enters on a guess.

---

## 2. Repository map (what exists now)

```
CSCI-513/
├── ARCHITECTURE_README.md     ← this file
├── README.md                  setup, test and run commands
├── TEAM_HANDOFF.md            JetAuto/JetAcker ROS topic inventory (hardware side)
├── pyproject.toml             package "coord"; Python ≥ 3.10; numpy, pyyaml, pandas, pyarrow, matplotlib
├── config/params.yaml         THE shared parameter file (rates, vehicle, CBF, network, lock)
│
├── coord_core/                ROS-free core: the same code will run in fastsim, Isaac and on the car
│   ├── messages.py            CarState (broadcast) and LockMsg (REQUEST / ACK / RELEASE)
│   ├── peer_table.py          latest state per peer, age τ, dead reckoning, UNKNOWN cutoff
│   ├── margin.py              r(τ) latency margin and own-state forward prediction
│   ├── nominal.py             path-following speed controller (knows nothing about safety)
│   ├── agent.py               one car: wires coord_core together; 4 variants (fastsim AND ROS run this)
│   ├── cbf_api.py             cbf_filter contract + stub CBF  ← CBF teammate replaces the body
│   ├── config.py              loads params.yaml into typed dataclasses
│   └── lock/
│       ├── regions.py         region = [s_enter, s_exit] interval on each path
│       ├── ordering.py        priority = (eta_enter, car_id)
│       └── protocol.py        LockClient: Ricart–Agrawala + leases + fencing
│
├── fastsim/                   headless simulator and experiment tooling
│   ├── channel.py             per-link delay (const/uniform/lognormal/trace) and loss (Bernoulli/Gilbert–Elliott/trace)
│   ├── dynamics.py            polyline paths + double integrator along the path
│   ├── agent.py               re-exports coord_core.agent (kept for old imports)
│   ├── world.py               the step loop; delivers messages; logs ground truth
│   ├── metrics.py             safety / liveness / throughput metrics from ground truth
│   ├── run.py                 run one scenario (optionally all 4 variants) + plot
│   ├── run_sweep.py           parameter grid → multiprocessing → results.parquet
│   ├── replay.py              rerun any sweep row bit for bit
│   └── scenarios/             intersection_4, intersection_N, merge_2, corridor_2,
│                              hil_cross_2 (first real-robot run: robot vs one ghost)
│
├── hwid/                      hardware ID from robot bags, no ROS needed: python -m hwid.report <bag>
├── verification/lockcheck.py  exhaustive bounded model check of the real LockClient
├── ros2_ws/                   ROS 2 (Humble) packages, tested in Docker
│   ├── src/coord_msgs/        CarState, LockMsg, AgentDiag, DriveCmd
│   ├── src/coord_ros/         coord_agent, netem_relay, sim_env, hw_adapter, fake_robot
│   │   └── launch/            sim (N cars), hil_dry_run (robot + ghost, one machine),
│   │                          hil + hil_ghosts (robot on the Jetson, ghosts on the laptop)
│   ├── docker/Dockerfile      ros:humble + numpy/pyyaml
│   └── tools/                 ros_test.sh (N-car run, bag replay, HIL dry run),
│                              hil_two_machine_test.sh (robot and laptop as two containers)
├── tests/                     15 test files, 390 tests (see §7)
├── docs/                      design docs, HW_MEASUREMENTS.md, RESULTS_STAGE2.md, img/
├── Robot_Description files/   ROS 2 URDF packages: JetAcker and MentorPi
└── tools/                     build_urdf.sh + viewer.html (3-D robot viewer, no ROS needed)
```

**Not built yet:** Isaac scenes (`sim_env` stands in for now; needs the JetAuto's
`jetauto_description`), frame calibration beyond "map origin = robot start", and the Stage 2
vehicle models. The real↔ghost link across two machines is `hil_ghosts.launch.py` plus
`netem_relay`'s pass-through for real cars, in place of a separate `hil_bridge`. Chrony is
set up on the robot; the laptop still needs it. The UPPAAL model was replaced by `verification/lockcheck.py`, which checks
the real code rather than a model of it.

**Running the ROS 2 layer** (Docker Desktop running):

```bash
docker build -t coord-ros ros2_ws/docker
docker run --rm -v "$PWD":/repo -v <bag dir>:/bag:ro coord-ros bash /repo/ros2_ws/tools/ros_test.sh
# inside ROS 2: ros2 launch coord_ros sim.launch.py scenario:=intersection_N delay:=lognormal:0.05,0.15
# two-machine rehearsal (two containers on one Docker network):
bash ros2_ws/tools/hil_two_machine_test.sh
```

**Real-robot runs** (Jetson container after `./relay_slam.sh`; robot at the start of a clear hallway):

```bash
# A. one machine: robot + simulated ghost, all on the Jetson
ros2 launch coord_ros hil_dry_run.launch.py
# B. two machines (same ROS_DOMAIN_ID, chrony on both). Start the LAPTOP FIRST:
#    sim_env holds the ghosts until the robot reports its pose
ros2 launch coord_ros hil_ghosts.launch.py scenario:=hil_cross_2               # laptop
ros2 launch coord_ros hil.launch.py scenario:=hil_cross_2 v_cap:=0.25          # robot
```

---

## 3. One car, one control step

Every car runs the same pipeline at `control_rate_hz` (20 Hz). This is
`fastsim/agent.py:Agent.step`:

```
 inbox (delayed, lossy)
   │
   ├─ CarState msgs ──► PeerTable.update()          store latest state per peer, stamp it
   │                        │
   │                        ▼
   │                   PeerTable.views(t)           age τ = t_now − stamp + ε
   │                                                dead-reckon to t_now
   │                                                margin r(τ) = ½·a_max·τ²
   │                                                τ > tau_max  →  UNKNOWN
   │                        │
   └─ LockMsg msgs ───► LockClient.step() ◄─────────┘
                            │  → stop_line ON unless GRANTED / INSIDE
                            │  → REQUEST / ACK / RELEASE messages to send
                            ▼
 own state ──► predict_own(t_act) ──► NominalController ──► cbf_filter(ego, peers, u_nom, stop_line)
                                          u_nom                    │
                                                                   ▼
                                                     u_safe (acceleration) ──► actuator
 own state ──► CarState broadcast (at state_rate_hz) ──► outbox ──► Channel
```

Key points:

- **Honest decentralization.** An `Agent` holds no reference to the world or to other
  cars. It sees only its own true state and its own inbox. Ground truth is used only for
  logging and metrics, never for control.
- **Actuation delay.** A command issued now acts `t_act` = 0.1 s later. The agent replays
  its in-flight commands to predict where it will be when the new command takes effect.
- **Neighbors exchange abstract state only:** position, velocity, an acceleration bound
  and a footprint radius. A JetAcker and a MentorPi can coordinate without knowing each
  other's dynamics. This matches the "transferable CBF" idea (Bousias et al.,
  arXiv 2602.03987).

---

## 4. The lease lock (`coord_core/lock/protocol.py`)

No shared queue, no leader. Each car keeps its **own replica** of "who goes next".

```
IDLE ──(within approach_horizon)──► WAITING_ACKS ──(ACK from every contender)──► GRANTED
  ▲                                                                                  │
  └───────── RELEASED ◄──(left region, send RELEASE)── INSIDE ◄──(crossed line)──────┘
```

| Rule | What it does |
|---|---|
| Priority `(eta_enter, car_id)` | Lower goes first. `eta_enter` is **frozen** at the first REQUEST, which gives FIFO by arrival and bounded waiting. A car that has already ACKed a request freezes its own ETA after that request's ETA, which keeps the order consistent with causality. |
| ACK now vs. defer | ACK at once if not contending or the requester has priority. Otherwise hold the ACK until we RELEASE. |
| GRANTED requires | An ACK for the current epoch from every contender, **no contender UNKNOWN**, and no peer's last-known footprint inside the region. |
| Fencing | Messages from an older epoch are dropped, so a late ACK can never create a second holder. |
| Lease | If the grant expires before entering, the car gives it back and re-requests with a new epoch. |
| Resend | REQUEST is re-sent every `request_period` (0.2 s) until granted, which covers lost packets. |

Stage 1 treats each region as **one lock**. Splitting an intersection into conflict zones
with ordered acquisition is planned for later.

---

## 5. Latency margin and the CBF contract

- **Margin** (`margin.py`): with dead reckoning, a peer seen τ seconds ago can be off by
  `r(τ) = ½·a_max·τ²`. The required gap to peer *j* becomes `d_min + r(τ_j)`. Past
  `tau_max` (0.5 s) the peer is **UNKNOWN**, and the car fail-safe stops before the region.
- **CBF contract** (`cbf_api.py`, specified in [docs/INTERFACES.md](docs/INTERFACES.md)):
  ```python
  u_safe, status, diag = cbf_filter(ego: EgoState, peers: list[PeerView],
                                    u_nom: tuple[float, float],
                                    stop_line: StopLine | None, params) 
  ```
  This is the **only** place where the concurrency code and the CBF code meet. The
  current body is a stub: a closed-form, discrete-time CBF along the path, with one
  constraint per peer plus one for the stop line, applying the tightest bound.
  **CBF teammate: replace the body of `cbf_filter`, keep the signature, and rerun
  `pytest`.**

---

## 6. The simulator (`fastsim/`)

Each world step (`world.py`) does the following:

1. The `Channel` delivers every message that is due into each car's inbox. Every directed
   link has its own delay and loss draw, so reordering happens naturally.
2. Each agent steps, in a seeded shuffled order (optionally with async phase offsets).
3. Commands go through the actuation-delay queue, then the double-integrator dynamics are
   integrated.
4. Ground truth and diagnostics are logged.

Everything flows from one numpy seed, so **any run reproduces bit for bit**.

The four **variants** are the ablations used in every experiment:

| Variant | Lock | CBF | Latency margin | Purpose |
|---|---|---|---|---|
| `full` | ✔ | ✔ | ✔ + UNKNOWN fail-safe | our method |
| `cbf_only` | ✘ | ✔ | ✔ | shows a CBF alone deadlocks |
| `cbf_no_margin` | ✔ | ✔ | ✘ (dead reckoning only) | shows the margin is needed under delay |
| `fifo_only` | ✔ | ✘ (stop line only) | – | shows a lock alone is not safe |

**Scenarios** (`fastsim/scenarios/*.yaml`, polylines + region boxes + cars):
`intersection_4` (4 symmetric arrivals), `intersection_N` (queues behind each other),
`merge_2`, `corridor_2`.

**Metrics** (`metrics.py`, computed only from ground truth):

- Safety: `min_h`, barrier `violations`, `collisions`, `mutex_violations`
- Liveness: `deadlock`, `max_wait`, `all_finished`
- Throughput: `time_to_clear`, `mean_speed`, `cars_per_minute`
- Diagnostics: QP infeasibility, fail-safe stops, message counts, realized delay p50/p95

---

## 7. Evidence so far

### Tests (all passing)

| File | Covers |
|---|---|
| `test_config.py`, `test_messages.py` | parameter loading; message (de)serialization |
| `test_regions_ordering.py` | region intervals, priority rule |
| `test_margin_peer_table.py` | r(τ), dead reckoning, UNKNOWN cutoff |
| `test_protocol.py` | lock state machine, deferral, fencing, leases |
| `test_protocol_property.py` | randomized property test: mutual exclusion, liveness and bounded waiting over 300 seeds (2000 with `COORD_PROPERTY_SEEDS=2000`) |
| `test_channel.py` | delay/loss models, Gilbert–Elliott stationary loss |
| `test_cbf_nominal.py` | stub CBF and nominal controller |
| `test_world.py` | isolation (agents can't see truth), determinism |
| `test_metrics.py` | metric definitions |
| `test_acceptance.py` | M2 claims over 20 seeds per case (marked `slow`) |
| `test_hwid.py` | rosbag2 reader and CDR decoders, geometry, odometry-echo detection |
| `test_ros_bridge.py` | ROS-free node logic: conversions, lane projection, SLAM-robust speed, watchdog, thread safety, 4 velocity-controlled cars through intersection_4 |
| `test_sweep.py` | Stage 2 grids, confidence intervals, replay with parameter overrides |
| `test_lockcheck.py` | exhaustive bounded check of the lock, plus a planted bug it must catch |

### Smoke sweep (480 runs)

Grid: 2 scenarios × 4 variants × 3 delay levels (p95 = 0.06 / 0.3 / 0.8 s) × 2 loss
settings (none, bursty Gilbert–Elliott) × 10 seeds. Each cell is the % of runs with at
least one event:

| Scenario | Variant | Collision | Deadlock | Mutex violation | Barrier violation |
|---|---|---|---|---|---|
| intersection_4 | **full** | **0** | **0** | **0** | **0** |
| intersection_4 | cbf_only | 0 | **100** | 100 | 0 |
| intersection_4 | cbf_no_margin | 0 | 0 | 0 | 0 |
| intersection_4 | fifo_only | 0 | 0 | 0 | 0 |
| intersection_N | **full** | **0** | **0** | **0** | **0** |
| intersection_N | cbf_only | 0 | **100** | 100 | 0 |
| intersection_N | cbf_no_margin | 0 | 0 | 0 | **65** |
| intersection_N | fifo_only | **100** | 0 | 0 | 100 |

What this shows:

- **A CBF alone deadlocks** at a symmetric intersection. The lock resolves it.
- **A lock alone is not safe**: `fifo_only` collides when cars queue.
- **The latency margin matters**: without it, queued cars break the barrier under
  delay. With it (`full`), nothing goes wrong, even past `tau_max`, because the car stops
  at the line (graceful degradation).

![min_h vs delay](docs/img/min_h_vs_delay.png)
![time to clear vs delay](docs/img/time_to_clear_vs_delay.png)
![intersection_4, seed 3, all variants](docs/img/intersection_4_seed3.png)

To regenerate: `python -m fastsim.run_sweep --name smoke --plot`, and to replay a row:
`python -m fastsim.replay results/smoke --row <id>`.

---

## 8. How to plug in your part

| You are working on | Touch | Don't touch |
|---|---|---|
| CBF (real filter) | body of `coord_core/cbf_api.py:cbf_filter` | its signature, `EgoState`/`PeerView`/`StopLine` fields (change them in INTERFACES.md first, with the team) |
| New scenario | add `fastsim/scenarios/<name>.yaml` | the loader |
| Vehicle numbers from hardware ID | `config/params.yaml` (`vehicle.drive` picks mecanum or ackermann) | hard-coded constants (there shouldn't be any) |
| ROS 2 / Isaac | `ros2_ws/src/coord_ros`; Isaac publishes `/carK/odom` and reads `/carK/cmd` (`DriveCmd`) like `sim_env` | `coord_core` must stay ROS-free |
| Hardware (JetAuto) | adapters for `StateSource` and the actuator; see `docs/HW_MEASUREMENTS.md` for topics and measured values | – |

Ground rules:

1. Only `config/params.yaml` holds numbers.
2. Nothing that computes a control input may read another car's true state.
3. Run `pytest` before pushing. Use `pytest -m "not slow"` for a quick check.

---

## 9. What's next (from the plan)

| Stage | Dates | Work |
|---|---|---|
| 2 | Oct 20 – Nov 2 | **done:** full sweeps and plots, ROS 2 `coord_agent` + `netem_relay` + `sim_env` + `hw_adapter`, exhaustive lock check. **Open:** Isaac N-car scene, Stage 2 vehicle models |
| 3 | Nov 3 – 23 | HIL: JetAuto (mecanum) + simulated "ghost" cars, chrony time sync, `tc netem`, measured latency traces |
| 4 | Nov 24 – Dec 1 | final experiments, figures, report |

Open question for the CBF teammate (from ARCHITECTURE.md §5): should `r(τ)` stay as an
inflated `d_min` per peer (the current default), or become a `φ(V)`-like term in the
transfer?

## 10. Further reading

| Doc | Read it for |
|---|---|
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | full design and the reasoning behind every rule |
| [docs/INTERFACES.md](docs/INTERFACES.md) | message fields, `cbf_filter` contract, parameter meanings |
| [docs/PLAN_STAGE1.md](docs/PLAN_STAGE1.md) | Stage 1 task list (T1–T11) and acceptance criteria |
| [docs/SCENARIO_SIM.md](docs/SCENARIO_SIM.md) | fastsim and Isaac scenarios, variants, metrics, sweeps |
| [docs/SCENARIO_HIL.md](docs/SCENARIO_HIL.md) | hardware-in-the-loop plan |
| [TEAM_HANDOFF.md](TEAM_HANDOFF.md) | original JetAuto topic snapshot (superseded where HW_MEASUREMENTS.md differs) |
| [docs/HW_MEASUREMENTS.md](docs/HW_MEASUREMENTS.md) | what the real robot runs, measured values, what is still missing |
| [docs/RESULTS_STAGE2.md](docs/RESULTS_STAGE2.md) | sweeps, ROS 2 runs and the lock check, with plots |
