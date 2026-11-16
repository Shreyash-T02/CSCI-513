# Delayed-message CBF investigation

The encounter velocity calculation has been corrected. The candidate still
stalls under delay and remains experimental, with `legacy` as the default.
No scheduler implementation, measured acceleration bound, clearance setting,
or timeout was changed during this investigation.

## Confirmed calculation error

The original encounter equation uses `|dv|² - radial_speed²` for squared
tangential relative speed. That expression is nonnegative when both terms
describe the same velocity. Its delay adaptation reduced radial speed by
`accel_bound * age` but kept the original `|dv|²`. This can make a squared
speed negative and impose unnecessary braking.

`robust_encounter_row` now uses separate conservative lower bounds:

```text
radial_lower = nominal_radial - velocity_error
tangent_sq_lower = max(norm(nominal_tangent) - velocity_error, 0)²
```

For fixed positions, clearance, braking parameters and responsibility split,
these bounds hold for every relative velocity in the specified error ball.
The row reduces to the original equation at zero velocity uncertainty. Tests
check that case, a stationary-pair counterexample, and 1,000 sampled velocity
errors across the normal and inflated-disc recovery branches. These are local
row checks, not a proof of closed-loop robustness with moving uncertainty sets,
actuation delay, sampled control and shared responsibility.

The original equations remain unchanged in the module for provenance and the
reference reproducer. Runtime lane encounters use the corrected adaptation.

## Model mismatch made explicit

Some lane constraints demand negative acceleration while the car is stationary.
That would require reversing, which the lane model cannot do. The scalar QP now
includes the next-step nonnegative-speed bound `a >= -v/dt`. Impossible requests
are reported as infeasible instead of being labelled feasible braking inputs.
The fallback is still maximum braking, which keeps a stopped plant stopped.

Diagnostics now include every scalar constraint, blocking rows, acceleration
intervals, message age, position and velocity uncertainty, distance, clearance,
and nominal/worst radial speeds.

## What still causes a stall

In a recorded `intersection_4`, seed 3 example, the car with no active scheduler
stop line is stationary and blocked by a crossing peer:

| Quantity | Value |
|---|---:|
| Peer state age | 0.155 s |
| Advertised acceleration-magnitude bound | 3.7 m/s² |
| Velocity uncertainty | 0.5735 m/s |
| Estimated centre distance | 1.0771 m |
| Inflated required clearance | 0.8044 m |
| Projected encounter constraint | approximately `0.5601 * a <= -0.3349` |

That row requires `a <= -0.598 m/s²`, while a stationary nonreversing car needs
`a >= 0`. The solver correctly reports no feasible lane acceleration.

As a diagnostic counterfactual, keeping the same estimated positions and
reported velocities but making the states fresh removes this conflict. It is
not a proposed runtime change: old data must retain its uncertainty.

This isolates the remaining problem to the motion/uncertainty model and lane
authority, rather than numerical solver failure. The controller considers
arbitrary unobserved peer acceleration, including motion toward the crossing.
It cannot safely infer a stationary peer's future motion from its last speed
or its scheduler waiting status alone.

## Reproducible results

Run from the repository root:

```bash
.venv/bin/python -m pytest -q -rx tests/test_cbf_uncertainty.py tests/test_cbf_integration.py
.venv/bin/python -m fastsim.investigate_cbf --scenario intersection_4 --seed 3
.venv/bin/python -m fastsim.validate_cbf --seeds 0 1 2 \
  --out results/cbf_investigation_comparison.json
```

The comparison still exits 1 because completion fails. Same four scenarios,
two network profiles and seeds 0–2 as the initial integration:

| Backend / version | Runs | Collisions | Clearance failures | Exclusion failures | Completion failures |
|---|---:|---:|---:|---:|---:|
| Legacy | 24 | 0 | 0 | 0 | 0 |
| Candidate before investigation | 24 | 0 | 0 | 1 | 9 |
| Candidate after correction | 24 | 0 | 0 | 0 | 9 |

Reported candidate infeasible ticks increase from 42,246 to 52,819 because the
new nonreversing constraint explicitly rejects previously accepted negative
accelerations at rest. This count change is not evidence of improved progress.
The old exclusion case remains available through the reference equation; zero
exclusion failures in the corrected sample does not validate the scheduler.

A separate `intersection_4`, seed 3, no-loss sweep completes at zero configured
delay, but stalls at configured delays of 25, 50, 100, 150 and 200 ms. All six
runs remain collision/clearance/exclusion clean. FastSim runs at 20 Hz, so these
configured delays are quantized by delivery/control steps; they do not establish
a hardware latency threshold. Local output is `results/cbf_delay_sweep.json`.

The full regression run passed 425 tests with one expected failure for the
reference exclusion case. The diagnostic wrapper also has a separate test
checking that tracing does not change simulation metrics.

## Corrected scheduler handoff

The earlier claim that the scheduler evicts a car already in INSIDE state when
its lease expires was incorrect. The implementation retains INSIDE until the
car reports physical clearance. A reference-encounter trace shows this sequence:

| Simulation time | Event |
|---|---|
| 16.55 s | Car 2's grant expires while it is still outside, moving at 0.164 m/s. It returns to WAITING_ACKS with commands still in flight. |
| 16.60 s | Car 3 receives a grant. |
| 16.75 s | Car 2 physically enters while still WAITING_ACKS. |
| 19.65 s | Car 3 enters too; shared-region exclusion fails. |

Reproduce and save the event trace without changing scheduler code:

```bash
.venv/bin/python -m fastsim.investigate_cbf --scenario intersection_N --seed 1 \
  --reference-encounter --out results/cbf_reference_trace.json
```

Question for the scheduler owner:

> How do we prevent entry after a grant expires when the car still has commands
> in flight? Before granting the next car, do we confirm that the previous car
> can stop outside, or keep its reservation until that stopping envelope clears?
> For CBF prediction, what timestamped, enforced stop-line or motion envelope can
> the scheduler/actuator interface provide? A WAITING flag alone is insufficient.

## Next controls work

1. Derive lane-consistent reachable position/velocity sets using validated peer
   path and motion bounds. Do not replace the advertised magnitude bound with
   a smaller convenient number, or assume a peer cannot move simply because
   its last reported speed was zero.
2. Decide whether to retain the shared-responsibility encounter barrier under
   lane restrictions or use a lane-specific robust stopping constraint. Account
   for peer intent only through an explicit enforced contract and its validity
   interval, including commands already in flight.
3. Repeat completion and safety comparisons, then delayed ROS simulation, before
   considering default promotion or hardware tests.
