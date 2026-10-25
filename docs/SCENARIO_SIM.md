# Scenario 1: Many cars, simulation only

Goal: produce the main results (safety and throughput versus latency and loss, compared
against baselines) with N simulated cars, plus a visual validation and demo in Isaac Sim.

Two simulators run the **same** `coord_core` code:

| | `fastsim` (headless Python) | Isaac Sim + ROS 2 |
|---|---|---|
| Purpose | sweeps, statistics, debugging protocol races | validation of representative runs, video, demo |
| Runs | thousands (Monte Carlo) | tens |
| Cars | 2–16 | 2–6 (GPU-bound) |
| Clock | discrete simulated time | `use_sim_time` |
| Network | `fastsim/channel.py` | `netem_relay` node using the same channel code |
| Process model | one process per **run**; agents are isolated objects | one process per **car** |

## A. fastsim

### A.1 How one run works

```
for step k (t = k·dt, dt = 1/control_rate_hz):
    1. channel.deliver(t)            → pushes due messages into each agent's inbox
    2. for each agent i (order shuffled by seed each step):
         own = world.true_state(i)    # agent sees ONLY its own true state
         agent.step(t, own, inbox_i)  # PeerTable → LockClient → nominal → cbf_filter
         outbox_i → channel.send(msg, t_send=t)   # channel samples delay/drop per link
    3. world.integrate(u_i for all i, dt)
    4. logger.record(t, true states, agent diagnostics)
```

- **Isolation:** an `Agent` holds no reference to `World` or to other agents. It receives
  `own` and `inbox` and returns `(u, outbox)`. A test enforces this (see the Stage 1 plan).
- **Determinism:** one `numpy.random.Generator` per run, split into child streams for the
  channel, the agent order and the initial conditions. The same seed reproduces the same
  run bit-for-bit. A protocol race found in a sweep can be replayed and stepped through.
- **Async stress mode (`--async`):** each agent's step is offset by a random phase in
  `[0, dt)`, and its send times carry that jitter, which breaks the lockstep alignment.
  This exposes ordering bugs hidden by synchronous steps.

### A.2 Channel model (`fastsim/channel.py`)

- **Per directed link (i→j):** a delay sampler and a loss model.
- **Delay:** `const`, `uniform(a,b)`, `lognormal(p50, p95)`, or `trace(file)`. A trace is a
  measured Wi-Fi delay sequence from HIL.
- **Loss:**
  - `bernoulli(p)`
  - `gilbert_elliott(p_gb, p_bg, loss_good, loss_bad)` for bursty Wi-Fi loss
  - `trace(file)`
- **Delivery:** a heap keyed by `(t_deliver, seq)`. Reordering arises naturally when delays
  differ.
- **Broadcasts** are expanded into one delivery per receiver, each with independent delay
  and loss.

### A.3 Scenarios (`fastsim/scenarios/*.yaml`)

| Scenario | Geometry | Regions | What it shows |
|---|---|---|---|
| `intersection_4` | 4 approaches, straight through, symmetric arrivals | 1 (the box) | the CBF-only deadlock, and the lock resolving it |
| `corridor_2` | single lane shared by 2 opposing cars, with passing bays | 1 (the corridor) | mutual exclusion over a long region; string stability for following cars |
| `merge_2` | two lanes merging into one | 1 (the merge zone) | ordering under asymmetric ETAs |
| `intersection_N` | 4 approaches with queues of cars | 1 | scaling with N and bounded waiting |

Each path is a polyline with arc length `s`. A region is an interval `[s_enter, s_exit]`
on each path that crosses it, and `s_stop = s_enter − stop_offset`.

### A.4 Controller variants (baselines)

| Variant | Lock | CBF | Margin | Expected result |
|---|---|---|---|---|
| `full` | yes | yes | `r(τ)` + fail-safe | no collisions, no deadlock below `tau_max`; degrades gracefully above it |
| `cbf_only` | no | yes | yes | safe, but deadlocks on symmetric `intersection_4` |
| `cbf_no_margin` | yes | yes | no | collisions or barrier violations as latency grows |
| `fifo_only` | yes | no | n/a | collisions under loss (two holders, or cars driving into each other) |
| `central_reservation` (optional) | perfect central scheduler | yes | n/a | upper bound on throughput |

### A.5 Metrics (`fastsim/metrics.py`), one row per run

All metrics come from the **ground-truth** log, never from agent beliefs.

- **Safety:**
  - `min_h`: minimum over time and car pairs of the true gap minus `d_min`
  - `violations`: count of `h < 0` episodes
  - `collisions`: count of footprint overlaps
  - `mutex_violations`: time with two cars physically inside one region
- **Liveness:**
  - `deadlock`: no car moved more than ε_v for T_dl seconds while some car had not
    finished
  - `max_wait`: longest time a car waited at a stop line
- **Throughput:** `time_to_clear`, `mean_speed`, `cars_per_minute`
- **Diagnostics:**
  - `qp_infeasible_count`, `fail_safe_stops`
  - message counts sent, dropped and delivered
  - p50/p95 of the realized delay

### A.6 Sweeps (`fastsim/run_sweep.py`)

```
grid = scenario × variant × N × delay_p50 × delay_p95 × loss_model × seed(0..S-1)
multiprocessing.Pool(processes=os.cpu_count()-1).imap_unordered(run_one, grid)
→ results/<sweep_name>/results.parquet  (+ sweep.yaml with the exact grid + git SHA)
```

- `run_one` is a pure function: it takes a config, returns a metrics row, and has no
  shared state.
- Any run can be replayed with `python -m fastsim.replay --row <id>`, which writes the full
  trajectory log and an animation.
- Plots (Stage 2): `min_h` and `violations` versus latency, and `time_to_clear` versus
  latency, one line per variant, with confidence bands over seeds.

## B. Isaac Sim + ROS 2

### B.1 Processes and topics

```
Isaac Sim (one process, GPU)
  spawns /car0../carN-1 (JetAcker URDF from Robot_Description files/Shaili's_Robot)
  publishes  /carK/odom  (ground truth)     subscribes /carK/cmd
  publishes  /clock

coord_agent  ×N  (one OS process each, namespace /carK, use_sim_time:=true)
  sub /carK/odom, /carK/inbox/{state,lock}
  pub /carK/cmd,  /carK/outbox/{state,lock}, /carK/diag

netem_relay  (one process)
  sub /car*/outbox/*  → Channel (same code as fastsim, same seed format) → pub /car*/inbox/*

rosbag2 recorder: /car*/odom, /car*/diag, /car*/outbox/*, /car*/inbox/*, /clock
```

- Only `netem_relay` sees every car's traffic. It acts as the "air", not as a coordinator:
  it never reads message contents except to route them.
- Inside `coord_agent`, the threading is a `MultiThreadedExecutor` with the control group
  and the comm group described in [ARCHITECTURE.md §6](ARCHITECTURE.md).

### B.2 Running an experiment

```
python ros2_ws/tools/run_experiment.py --scenario intersection_4 --n 4 \
    --variant full --delay lognormal:p50=0.04,p95=0.12 --loss ge:0.02,0.3 --seed 3
```

1. Load the scenario YAML (the same file as fastsim). Generate the Isaac stage (roads,
   region markers) and the spawn poses.
2. Launch Isaac headless or with GUI, wait for `/clock`, then launch N `coord_agent`
   processes, `netem_relay` and `rosbag2`.
3. Stop when all cars finish or on timeout. Tear everything down.
4. Convert the bag to the fastsim log format and run `fastsim/metrics.py`. This produces
   the same metrics row, so Isaac points can be overlaid on the fastsim plots.
5. Log the real-time factor. When it falls below 0.5, flag the run (the sim clock is still
   consistent, but wall-clock latency injection would not be).

### B.3 Cross-check between simulators

For three or four configurations, run the same scenario and seed in both simulators and
compare `min_h`, `time_to_clear` and lock ordering. They will not match exactly (different
dynamics fidelity), but the ordering of cars and the safety outcome should match. This is
the evidence that fastsim results transfer.
