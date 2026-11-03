# Stage 2 results

All sweeps use the measured actuation delay `t_act` = 0.30 s ([HW_MEASUREMENTS.md](HW_MEASUREMENTS.md)).
Each sweep folder holds `results.parquet`, `sweep.yaml` (grid and git SHA) and a
`params.yaml` snapshot, so any row replays bit for bit:

```bash
python -m fastsim.run_sweep --name degradation --plot     # 2240 runs, ~4 min on 15 workers
python -m fastsim.run_sweep --name tau_max --plot         # 280 runs
python -m fastsim.run_sweep --name loss --plot            # 540 runs
python -m fastsim.replay results/degradation --row <id>
```

Shaded bands are 95% confidence intervals over seeds (Wilson intervals for rates, so
0 events in 20 runs still shows a 0–16% band).

## 1. Safety and liveness versus latency (`degradation`)

Grid: 4 scenarios × 4 variants × delay p95 ∈ {0.06, 0.15, 0.3, 0.45, 0.6, 0.8, 1.0} s
(p50 = p95/3) × loss ∈ {none, bursty Gilbert–Elliott 2%} × 10 seeds = 2240 runs. The dotted
line is `tau_max` = 0.5 s.

**`full` has no collisions, barrier violations or deadlocks in any of its 560 runs, up to
twice `tau_max`.** Every baseline fails where the design says it should.

Share of runs with a collision or barrier violation:

| Scenario | Variant | p95 = 0.06 s | 0.3 s | 0.6 s | 1.0 s |
|---|---|---:|---:|---:|---:|
| intersection_N | **full** | **0%** | **0%** | **0%** | **0%** |
| intersection_N | cbf_no_margin | 5% | 70% | 100% | 100% |
| intersection_N | fifo_only | 100% | 100% | 100% | 100% |
| corridor_2 | cbf_only | 95% | 20% | 20% | 20% |
| all four | **full** | **0%** | **0%** | **0%** | **0%** |

Deadlocks: `cbf_only` deadlocks in 100% of runs at `intersection_4`, `intersection_N` and
`corridor_2`. No other variant deadlocks.

![unsafe vs delay](img/stage2/unsafe_vs_delay.png)
![deadlock vs delay](img/stage2/deadlock_vs_delay.png)

**Graceful degradation.** Past `tau_max`, `full` stays safe by stopping at the line, and
pays in throughput. Median time to clear on `intersection_N` goes from 68.2 s at p95 =
0.06 s to 70.4 s at 1.0 s (+3%). Fail-safe stops per run rise from 1.2 to 150.

![time to clear vs delay](img/stage2/time_to_clear_vs_delay.png)
![fail-safe stops vs delay](img/stage2/fail_safe_stops_vs_delay.png)

## 2. Choosing `tau_max` (`tau_max`)

`full` on `intersection_N` with bursty loss, `tau_max` ∈ {0.25, 0.5, 0.75, 1.0} s:

| `tau_max` | unsafe runs | deadlocks at p95 = 1.0 s | clear time at p95 = 0.8 s | fail-safe stops at 0.6 s |
|---:|---:|---:|---:|---:|
| 0.25 s | 0% | **100%** | 96.3 s | 418 |
| **0.50 s** | 0% | 0% | 69.6 s | 14 |
| 0.75 s | 0% | 0% | 69.4 s | 0.9 |
| 1.00 s | 0% | 0% | 69.4 s | 0.2 |

- A cutoff below the typical delay never loses safety, but it loses liveness: every
  peer looks UNKNOWN, so every car waits at its line.
- Larger cutoffs were still safe here, because `r(τ)` grows with τ. That safety depends
  on the advertised `a_max`, which has **not** been measured on the robot yet. Keep
  `tau_max` = 0.5 s until the step tests give `a_max` and `a_brake`, then revisit.

![tau_max: time to clear](img/stage2/tau_max_time_to_clear.png)
![tau_max: fail-safe stops](img/stage2/tau_max_fail_safe_stops.png)

## 3. Packet loss (`loss`)

Delay fixed at p50 = 50 ms, p95 = 150 ms. Loss is Bernoulli up to 50%, plus bursty
Gilbert–Elliott. `full` is safe and live at every loss level on both intersections, and
`intersection_N` clear time grows by at most 1.4%. `cbf_no_margin` gets steadily worse
with loss on `intersection_N`, up to 90% unsafe runs at 50% loss, because loss makes
peer states older.

![unsafe vs loss](img/stage2/unsafe_vs_loss.png)

## 4. The same code under ROS 2

`ros2_ws/tools/ros_test.sh` (run in the `ros:humble` container) launches one
`coord_agent` **process** per car. The cars talk only through `netem_relay`, which uses
the fastsim channel with p50 = 50 ms, p95 = 150 ms and ~3% loss. Each robot tracks its
speed setpoint after the measured 0.30 s delay. Ground truth from `sim_env`:

| Scenario | Cars (processes) | All finished | Min gap | Collision | Max cars inside |
|---|---:|---|---:|---|---:|
| intersection_4 | 4 | yes | 0.80 m | no | 1 |
| intersection_N | 8 | yes | 0.66 m | no | 1 |
| merge_2 | 2 | yes | 1.62 m | no | 1 |
| corridor_2 | 2 | yes | 0.79 m | no | 1 |

`hw_adapter` was also replayed against Nirmal's real Nov 3 bag:
- It tracks the SLAM pose: x from −0.02 to 0.30 m.
- Its pose-based speed reads ±0.080 m/s on the 0.08 m/s legs.
- It clamps commands to `v_cap`, zeroes stale commands, and latches the e-stop.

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
