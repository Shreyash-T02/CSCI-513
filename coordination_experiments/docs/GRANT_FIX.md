# Grant commitment and discovery — November 19, 2026

Integrated selected scheduler changes from stage2 (`801e3cf`, discovery wait) and
`fix/granted-commit-point` (`774c700`, lease commitment/reported occupancy).
Changes are applied to `vendor/coord_stack/coord_core/` and the separately frozen
campus `vendor/coord_core/`. Both agents retain their measurement-timestamp
handling and now pass measured own speed into the lock. The parent team's files,
map geometry, vehicle/configuration values and CBF equations are unchanged.

## Behavior

- Each request epoch waits `tau_max + 1/state_rate_hz` before granting, including
  when the peer table is initially empty. The existing bounded-delivery and
  known-contender checks still apply.
- A grant cannot expire if stopping with the whole footprint outside the region
  cannot be guaranteed. Such a car is logically INSIDE even before physical entry;
  it retains permission until its reported footprint has passed the exit.
- Occupancy checks use peer-reported position, rather than extrapolating a car
  out of the region. Existing UNKNOWN handling remains in place.

The local extension addresses the upstream question about positive commands
already in flight. Let T be the larger of configured actuation delay and its
rounded command-queue duration. The commitment test uses:

```text
s + v*T + 0.5*a_max*T*T + (v + a_max*T)^2/(2*a_brake) >= s_enter - radius
```

This includes braking from the increased speed, as well as extra delay travel.
It assumes maximum commanded positive acceleration throughout the delay instead
of trusting individual queue entries. It deliberately ignores speed saturation
in this upper envelope, so it can retain a grant earlier/longer. CBF feasibility
and completion must still be checked separately. The configured acceleration,
delay and guaranteed-braking model remains an assumption, not new hardware
validation. No clearance or uncertainty bounds were reduced.

## Reproduced results

`intersection_N`, seed 1, delay `lognormal:0.1,0.3`, loss `ge:0.006,0.3`:

| Controller stimulus | Mutex overlap | Collisions / clearance violations | Cars finished |
|---|---:|---:|---:|
| Original reference, before integration | 100.35 s | 0 / 0 | 0 |
| Original reference, after integration | 0 s | 0 / 0 | 0 |
| Current corrected encounter model, after integration | 0 s | 0 / 0 | 0 |

**CBF-02 is fixed for this regression; CBF-01 still deadlocks.** The test retains
the original reference encounter stimulus and is now a normal passing regression
instead of a strict expected failure. Historical results are preserved.

Validation completed:

- Full controller/FastSim/ROS-free suite: 431 passed. A subsequent targeted run of
  all 16 protocol tests includes the two added positive-in-flight cases.
- Both new in-flight tests fail with the upstream constant-speed envelope and
  pass with the local extension. They cover underestimated braking speed and a
  stationary car with positive pending commands.
- Campus integration: 23 passed; synthetic MuJoCo: 16 passed; isolation: 4 passed.
- Bounded lock checking passes at `(cars, delay steps, lost messages, stall steps)`
  `(2,3,2,0)`, `(2,2,2,8)` and `(3,1,1,0)`. The checker now starts with empty peer
  tables and includes epoch request time in state deduplication. Its finite,
  scripted-motion/reliable-state assumptions are unchanged; it is not a proof of
  continuous vehicle stopping dynamics.
- Full-map legacy intersection, delayed requests and merge all complete safely
  with point cloud enabled. Scaled `lane_qp` braking also passes, minimum body gap
  0.3714506455 m versus required 0.300 m, with zero physical contacts.

These results do not reproduce the teammate's entire 560-run degradation sweep,
and no ROS runtime or physical-robot validation was performed in this update.
Detailed metrics and upstream provenance are in
[grant_fix_validation.json](provenance/grant_fix_validation.json).

## Reproduce

From `coordination_experiments/`:

```bash
.venv/bin/python run.py test core
.venv/bin/python run.py test campus
.venv/bin/python run.py test synthetic
.venv/bin/python run.py test isolation
.venv/bin/python run.py cbf-trace --scenario intersection_N --seed 1 --reference-encounter --out results/grant_fix/recheck_reference.json
.venv/bin/python run.py cbf-trace --scenario intersection_N --seed 1 --out results/grant_fix/recheck_current.json
.venv/bin/python run.py lockcheck --cars 2 --delay 3 --loss 2
.venv/bin/python run.py lockcheck --cars 2 --delay 2 --loss 2 --stalls 8
.venv/bin/python run.py lockcheck --cars 3 --delay 1 --loss 1
```

Trace collection writes the real failed-completion verdict; generating a trace
successfully does not mean the experiment passed. Next work remains the CBF-01
completion model and choosing suitable existing roads for scaled campus cases.
