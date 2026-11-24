# Campus CBF progress: explicit forward-lane model — November 20, 2026

The two scaled campus configurations now select an experimental
`forward_lane_stopping_tubes` motion contract for `lane_qp`. The mapped
intersection and delayed-request runs complete with the original numeric safety
parameters. This is a scoped model change, not a global closure of CBF-01 or a
hardware safety certificate. The generic FastSim and ROS paths keep the original
Cartesian handoff model and its known completion limitation.

## What the trace showed

At message age 0.155 s, the advertised 3.7 m/s² acceleration-magnitude bound gives
a velocity-error radius of 0.5735 m/s. A stopped car in the delayed mapped case
received a row `0.687444*a <= -0.374923`: it demanded approximately -0.545 m/s²
while the no-reversal constraint required `a >= 0`. Returning braking repeatedly
could not satisfy both. The row was based on Cartesian velocity uncertainty;
it allowed lateral/reverse peer motion which the configured forward-lane model
does not execute. The original row is retained for unconfigured callers and
reproduction, not clipped or relabeled feasible.

The reproduced inputs and before/after metrics are recorded in
[cbf01_lane_validation.json](provenance/cbf01_lane_validation.json).

## New contract and assumptions

Each agent receives a copy of the public route polylines, its own measurement,
and its own received `CarState` messages. It never reads another vehicle's actual
simulation state. Scheduler permission does not remove a pairwise constraint.

The model requires every participating car to:

- follow its published route with nonnegative progress and the configured speed
  bound, within `transfer_eps` of the lane;
- use the homogeneous configured vehicle limits and cooperative braking filter;
- honor the configured reaction/actuation delay and guaranteed braking bound.

These are additional explicit motion/capability assumptions. Current and received
poses are checked for lane consistency; such checks do not independently prove
future physical tracking. Violations or missing geometry cause full braking with
`lane_contract_violation`. UNKNOWN peers still cause unconditional fail-safe
braking, and future-dated reports retain the existing UNKNOWN handling.

For a known peer, its complete `r(tau)` becomes uncertainty in route progress,
intersected with non-reversal. The future tube includes a control cycle and queued
actuation at the speed bound, followed by its maximum stopping reach at the
guaranteed braking bound. The 3.7 bound is preserved; velocity uncertainty is
bounded additionally by the existing physical speed limit. It is not replaced
by the smaller nominal acceleration or braking parameter.

For each candidate ego acceleration, the filter includes ego travel already in
flight, one new command cycle and full-braking continuation. Exact polyline
segment distance checks the entire spatial swept tubes, including vertices and
crossings. The required separation still includes both radii, `d_min`, both
transfer allowances and the sampling buffer. A monotone interval search finds
the closest feasible scalar acceleration to the nominal command. The existing
stop-line bound remains simultaneous.

This is a discrete backup-filter formulation, not an algebraically equivalent
rewrite of the controls teammate's original derivative row. Background on backup
CBF methods: [Chen, Singletary and Ames, formulation/comparative study](https://arxiv.org/abs/2104.11332).
That paper does not constitute a proof or certification of this implementation.

## Activation boundary

Only `config/scaled/intersection.yaml` and `config/scaled/delay_window.yaml` opt
in through `motion_contract`. The campus runner supplies public routes only for
that explicit contract. `Agent(public_routes=None)` preserves the old behavior.
Legacy mode, full-map cases, braking, generic FastSim and ROS remain on their
previous controllers. Unsupported contract names fail validation.

A broad prototype rollout failed the following/braking objective and did not
resolve the older generic FastSim case; it was rejected. Keeping braking on its
previous tested controller preserves the actual moving-leader experiment and
its clearance result. No test expectation was relaxed to conceal that failure.

## Observed results and limits

Seeds 1 and 3, cloud enabled:

| Scaled case | Before lane_qp completion (seed 3) | After completion | Minimum after body gap |
|---|---|---|---:|
| Intersection, no delay/loss | 1/3 by 180 s | 3/3, PASS | 0.401667 m |
| Delayed requests, 150 ms, no loss | 0/3 by 180 s | 3/3, PASS | 0.396992 m |

The 150 ms case also passes with 5% Bernoulli loss at seed 3. The mapped
intersection passes seed 1 with `lognormal:0.1,0.3` delay and `ge:0.006,0.3`
burst loss, minimum body gap 0.400819 m. These runs have no
contacts, shared-region overlaps or mapped-surface departures. The required body
gap remains 0.300 m, collision radius 0.200 m, acceleration-magnitude bound
3.7 m/s², guaranteed braking 0.8 m/s² and actuation delay 0.30 s.

Observed PASS is the experiment's measured safety/completion gate. Some stop-line
infeasibility fallback ticks remain. The 5% loss run also records a few temporary
`backup_tubes_overlap` fallbacks. Those are reported as infeasible with full
braking, never claimed to carry a valid certificate. No end-to-end robust
invariance or physical safety proof is claimed from these runs. More seeds,
calibration and fault/recovery validation remain necessary before promotion.

The preserved scaled braking run still passes on the original Cartesian model:
leader speed at the brake event is 0.349974 m/s and minimum body gap is
0.371451 m. The generic Cartesian seed 1 completion issue remains open.

![Mapped lane_qp progress with actual scheduler/CBF status](figures/cbf01_lane_progress.png)

Validation: 433 existing core tests, 10 additional path-model tests, 28 campus
tests and 4 isolation checks pass.

## Reproduce

From `coordination_experiments/`:

```bash
.venv/bin/python run.py campus --map scaled --scene intersection --backend lane_qp --pointcloud --viewer
.venv/bin/python run.py campus --map scaled --scene delay_window --backend lane_qp --pointcloud --viewer
.venv/bin/python experiments/usc_campus_experiments/tools/trace_cbf.py --cartesian --seconds 35 --out results/cbf01_before.json
.venv/bin/python experiments/usc_campus_experiments/tools/trace_cbf.py --seconds 60 --out results/cbf01_after.json
.venv/bin/python run.py test campus
.venv/bin/python run.py test core
.venv/bin/python run.py test isolation
```

Trace creation exits successfully when it writes a report; read the actual
experiment verdict inside that report. A five-second trace is incomplete by
design. Before/after replay outputs and rejected prototypes remain under ignored
`results/cbf01/`; tracked provenance preserves the relevant evidence.
