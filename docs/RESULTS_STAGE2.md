# Stage 2 results

> **Superseded.** These are the Stage 2 numbers (November). The final report
> ([`report/CSCI513_Final_Report.pdf`](report/CSCI513_Final_Report.pdf)) has the final ones, re-run
> after later fixes: lock check 137 235 / 178 775 / 82 781 states, and a radio-blackout sweep that
> found and fixed a case in which the design below was unsafe (silent peers dead-reckoned without
> limit).

All sweeps use the robot's measured parameters from [HW_MEASUREMENTS.md](HW_MEASUREMENTS.md)
(Nov 3 and Nov 8 recordings): `t_act` = 0.30 s, `v_max` = 0.5 m/s, `a_brake` = 0.8 m/s²,
and peers assume up to `a_bound` = 3.7 m/s². Each sweep folder holds `results.parquet`,
`sweep.yaml` (grid and git SHA) and a `params.yaml` snapshot, so any row replays bit for bit:

```bash
python -m fastsim.run_sweep --name degradation --plot     # 2240 runs, ~4 min on 15 workers
python -m fastsim.run_sweep --name tau_max --plot         # 280 runs
python -m fastsim.run_sweep --name loss --plot            # 540 runs
python -m fastsim.run_sweep --name measured_net --plot    # 320 runs on the real Wi-Fi trace
python -m fastsim.replay results/degradation --row <id>
```

Shaded bands are 95% confidence intervals over seeds (Wilson intervals for rates, so
0 events in 20 runs still shows a 0–16% band).

## 0. On the network we actually measured (`measured_net`)

Every scenario and variant runs on Nirmal's Nov 8 Wi-Fi trace: 2400 pings, p50 2.4 ms,
p95 51 ms, max 95 ms, 0 losses. Each RTT is used as a one-way car-to-car delay (a
conservative choice). There are 10 seeds, with and without extra bursty loss:

| Scenario | Variant | Unsafe runs | Deadlocks | Time to clear (median) | Fail-safe stops per run |
|---|---|---:|---:|---:|---:|
| all four | **full** | **0%** | **0%** | same as zero latency | ≤ 1.7 |
| intersection_N | fifo_only | 100% | 0% | 68.6 s | 1.4 |
| intersection_4, intersection_N, corridor_2 | cbf_only | 0–5% | **100%** | – | 0 |
| all four | cbf_no_margin | 0% | 0% | same as full | 0 |

At this latency the lock is what matters. Without it, cars deadlock (`cbf_only`), and
the CBF is what keeps queues safe (`fifo_only` collides). The latency margin has almost
nothing to do at a 2 ms median delay, so `cbf_no_margin` is also safe here. It earns its
place when Wi-Fi degrades (sections 1 and 3).

## 1. Safety and liveness versus latency (`degradation`)

Grid: 4 scenarios × 4 variants × delay p95 ∈ {0.06, 0.15, 0.3, 0.45, 0.6, 0.8, 1.0} s
(p50 = p95/3) × loss ∈ {none, bursty Gilbert–Elliott 2%} × 10 seeds = 2240 runs. The dotted
line is `tau_max` = 0.5 s.

**`full` has no collisions, barrier violations or deadlocks in any of its 560 runs, up to
twice `tau_max`.** Every baseline fails where the design says it should.

Share of runs with a collision or barrier violation:

| Scenario | Variant | p95 = 0.06 s | 0.3 s | 0.6 s | 1.0 s |
|---|---|---:|---:|---:|---:|
| all four | **full** | **0%** | **0%** | **0%** | **0%** |
| intersection_N | cbf_no_margin | 0% | 15% | 100% | 100% |
| intersection_N | fifo_only | 100% | 100% | 100% | 100% |
| corridor_2 | cbf_only | 10% | 40% | 10% | 0% |

Deadlocks: `cbf_only` deadlocks in 100% of runs at `intersection_4`, `intersection_N` and
`corridor_2`. No other variant deadlocks.

![unsafe vs delay](img/stage2/unsafe_vs_delay.png)
![deadlock vs delay](img/stage2/deadlock_vs_delay.png)

**Graceful degradation.** Past `tau_max`, `full` stays safe by stopping at the line, and
pays in throughput. Median time to clear on `intersection_N`:

| delay p95 | 0.06 s | 0.15 s | 0.3 s | 0.6 s | 0.8 s | 1.0 s |
|---|---:|---:|---:|---:|---:|---:|
| time to clear | 68.6 s | 68.7 s | 69.0 s | 70.9 s | 75.1 s | 85.5 s (+25%) |
| fail-safe stops per run | 1.4 | 1.3 | 2.5 | 7.8 | 42 | 209 |

![time to clear vs delay](img/stage2/time_to_clear_vs_delay.png)
![fail-safe stops vs delay](img/stage2/fail_safe_stops_vs_delay.png)

**What the measured parameters changed.** With the earlier placeholder values (peers
assumed 1.0 m/s², `a_brake` = 1.5 m/s²), the clear time at p95 = 1.0 s was 70.4 s. The
robot can decelerate at 3.7 m/s² in a hard stop, so peers now keep wider margins for it.
That costs throughput only at very bad latencies (85.5 s at p95 = 1.0 s). At the measured
latency nothing changes (68.6 s vs 68.2 s). Safety was 0% unsafe for `full` both before
and after. The earlier sweeps are kept in `results/pre_nov8/`.

## 2. Choosing `tau_max` (`tau_max`)

`full` on `intersection_N` with bursty loss, `tau_max` ∈ {0.25, 0.5, 0.75, 1.0} s:

| `tau_max` | unsafe runs | deadlocks at p95 = 0.8 / 1.0 s | clear time at p95 = 0.8 s | fail-safe stops at 0.6 s |
|---:|---:|---:|---:|---:|
| 0.25 s | 0% | 10% / **100%** | 96.4 s | 431 |
| **0.50 s** | 0% | 0% / 0% | 75.0 s | 15 |
| 0.75 s | 0% | 0% / 0% | 74.6 s | 1.8 |
| 1.00 s | 0% | 0% / 0% | 74.6 s | 0.0 |

- A cutoff below the typical delay never loses safety, but it loses liveness: every
  peer looks UNKNOWN, so every car waits at its line.
- **Keep `tau_max` = 0.5 s.** It is 10× the measured p95 (51 ms). At that latency it
  costs nothing (about 2 fail-safe stops per run), and it still holds up when Wi-Fi gets
  10× worse. Larger cutoffs were also safe, now with the measured 3.7 m/s² peer bound in
  `r(τ)`, but they only help at latencies we have not seen.

![tau_max: time to clear](img/stage2/tau_max_time_to_clear.png)
![tau_max: fail-safe stops](img/stage2/tau_max_fail_safe_stops.png)

## 3. Packet loss (`loss`)

Delay fixed at p50 = 50 ms, p95 = 150 ms. Loss is Bernoulli up to 50%, plus bursty
Gilbert–Elliott. `full` is safe and live at every loss level on both intersections, and
`intersection_N` clear time stays within 68.6–70.6 s (+3%). `cbf_no_margin` is unsafe in up
to 70% of `intersection_N` runs (at 50% loss), because loss makes peer states older.
`fifo_only` is unsafe in every `intersection_N` run.

![unsafe vs loss](img/stage2/unsafe_vs_loss.png)

## 4. The same code under ROS 2

`ros2_ws/tools/ros_test.sh` (run in the `ros:humble` container) launches one
`coord_agent` **process** per car. The cars talk only through `netem_relay`, which uses
the fastsim channel with p50 = 50 ms, p95 = 150 ms and ~3% loss. Each robot tracks its
speed setpoint after the measured 0.30 s delay. `sim_env` publishes `/clock`, and every
other node runs on it (`use_sim_time`). Ground truth from `sim_env`, with the Nov 8
parameters:

| Scenario | Cars (processes) | All finished | Min gap | Collision | Max cars inside |
|---|---:|---|---:|---|---:|
| intersection_4 | 4 | yes | 0.80 m | no | 1 |
| intersection_N | 8 | yes | 0.72 m | no | 1 |
| merge_2 | 2 | yes | 1.64 m | no | 1 |
| corridor_2 | 2 | yes | 0.79 m | no | 1 |

`hw_adapter` was also replayed against Nirmal's real Nov 3 bag:
- It tracks the SLAM pose: x from −0.02 to 0.30 m.
- Its pose-based speed reads ±0.080 m/s on the 0.08 m/s legs.
- It caps commands at `v_max` = 0.5 m/s and ramps setpoints at `a_max`.
- It zeroes stale commands and latches the e-stop.

**Clock robustness (found Nov 9).** Docker Desktop's VM wall clock started stepping by
up to ~6 s. All runs failed until three changes went in:
- `sim_env` became the `/clock` source, with its timers on the steady clock.
- `hw_adapter` runs its output timer, watchdog and rate limit on the monotonic clock.
- The probe uses the monotonic clock as well.

With those changes everything above passes while the VM clock is still stepping. The
lesson for the real robot:
- A wall-clock step must never stall the command stream or the watchdog, and now it can't.
- Message stamps still use wall time, so **chrony on the Jetson must slew, not step**.
  This is part of the ε assumption.

## 5. Exhaustive check of the lock (`verification/lockcheck.py`)

Every behaviour of the real `LockClient` code is explored within these bounds:
- Each lock message is delayed by any 0..D steps of 0.1 s, so any reordering within that window.
- Up to K messages are lost over the whole run.
- A granted car can be held up for up to S steps, which makes leases expire.

| Cars | D | K | S | Reachable states | Result |
|---:|---:|---:|---:|---:|---|
| 2 | 3 (0.3 s) | 2 | 0 | 192 334 | mutual exclusion + bounded liveness hold |
| 2 | 2 | 2 | 8 | 358 156 | hold |
| 3 | 1 | 1 | 0 | 182 459 | hold |

The checker catches a planted bug where a receiver never defers its ACK: two holders
appear at step 5.

**Startup race found and fixed (Nov 12).** The first real-robot scenario, `hil_cross_2`,
starts both cars inside the approach zone. Each car requested the lock before it had heard
from anyone, saw an empty peer table, and granted itself at once. In fastsim that meant two
holders and both cars inside the box. The fix: a grant also needs the request to have been
out for the discovery time `tau_max + 1/state_rate_hz` (0.55 s), so every live contender
has been heard under the delivery bound. This costs nothing in normal driving, because
requests start 2 m before the line. The checker missed the race because it gave cars perfect
peer knowledge at step 0. It now starts with empty peer tables, and with the fix removed it
finds two holders at step 1 (`test_checker_catches_granting_before_discovery`).

Limits, stated plainly:
- **CarState is assumed reliable** (delivered one step late, never lost). Lossy CarState
  is covered by the randomized property test (300 seeds per CI run).
- **Epoch fencing on ACKs is not exercised.** A planted bug that accepts stale-epoch ACKs
  is not caught within these bounds (358 156 states with leases expiring). A stale ACK
  can only matter if it arrives after its lease expired and the car re-requested. Leases
  last at least ~0.6 s past the grant, and exhaustive search reaches 0.3 s of delay; the
  next bound exceeds 2 million states. So fencing guards against ACKs delayed by more than
  a lease (~1 s), which is rare on Wi-Fi. It is covered directly by
  `test_stale_ack_from_old_epoch_is_rejected`, not by this search.
