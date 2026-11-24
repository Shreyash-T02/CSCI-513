November 20 campus update: a separately configured public-route backup model
restores progress in the two scaled campus cases. The generic FastSim/ROS
Cartesian model and its CBF-01 limitation are unchanged. See the extension's
[model assumptions and evidence](../../../docs/CBF01_PATH_MODEL.md).

# Controls CBF integration — November 14, 2026

The controls handoff is integrated as the experimental `lane_qp` backend.
The existing `legacy` backend remains the default. **Do not enable `lane_qp`
on hardware: the delayed-message comparison fails the readiness gate.**

## November 19 update: CBF-02 scheduler integration

Selected discovery-time changes from stage2 (`801e3cf`) and the grant fix
(`774c700`, fix/granted-commit-point) are integrated in the standalone copies.
The parent team files remain unchanged. We extend the upstream commitment
check to include positive acceleration throughout the command delay and braking
from the resulting speed; see INTERFACES.md. Occupancy uses reported position.
The former strict-xfail reference-encounter regression is now a normal test.

Seed 1 intersection_N, lognormal:0.1,0.3 delay and ge:0.006,0.3 loss:
reference mutex overlap falls from 100.35 s to zero, with zero clearance
violations/collisions. Zero cars finish both before and after. The corrected
encounter model also has zero overlap but still deadlocks: CBF-01 is open.
This change fixes admission, not the CBF completion model.

## Layout and ownership

| Location | Responsibility |
|---|---|
| `coord_core/cbf/barriers.py` | Original equations and corrected encounter velocity uncertainty |
| `coord_core/cbf/SOURCE.md` | Source path, checksum, and adaptation boundary |
| `coord_core/cbf/lane.py` | Lane-constrained QP, discrete guards, input checks, fallback diagnostics |
| `coord_core/cbf_api.py` | Existing public API and backend selection |
| `coord_core/peer_table.py` | Peer position prediction, age, position uncertainty; carries acceleration bound |
| `coord_core/agent.py` | Scheduler stop line and prediction through commands already in flight |
| `fastsim/validate_cbf.py` | Reproducible comparison and machine-readable readiness report |
| `fastsim/investigate_cbf.py` | Blocking constraints, received-state snapshots, and lock-event trace |
| `tests/test_cbf_integration.py` | Barrier feasibility, stop line, stale peers, simulations, known exclusion regression |

Only the required barrier equations were imported. The archive's separate ROS
motor node, message package, duplicate workspaces, plots, and generated reports
are not dependencies. Runtime code has no dependency on Downloads.

## Control and uncertainty contract

The path simulator and coordination API command forward acceleration, rather
than free XY acceleration. The adapter substitutes `a_xy = heading * a_lane`
into each imported row **before solving**. The resulting scalar QP is solved
exactly by intersecting acceleration intervals and projecting the nominal input
onto that interval. It does not solve freely in XY and discard lateral motion.

The scheduler stop-line bound and the existing discrete peer stopping guards
remain simultaneous constraints. Conflicting rows trigger maximum braking and
`INFEASIBLE_FALLBACK`; this fallback does not guarantee satisfaction of infeasible
constraints. The lane backend assumes peers share the local guaranteed braking
capability and transfer allowance. Heterogeneous JetAuto/RPi integration needs
an explicit per-peer capability contract first.

`PeerTable` predicts peer positions and supplies their position uncertainty once.
The adapter adds the handoff's velocity-age allowance using the advertised
acceleration-magnitude bound. Guaranteed braking remains a separate quantity.
Unknown peers cause braking regardless of distance to their last reported
position. This deliberately favors stopping and can prevent progress after loss.
Future-dated peer states beyond clock tolerance are marked unknown.

The ROS input boundary preserves odometry measurement timestamps, rejects stale
or future-dated own state, publishes a zero speed/lateral/yaw command during that
condition, and clears the modeled command queue before recovery. Its timeout is
`rates.odom_timeout_s`. The existing `hw_adapter` retains the motor watchdog and
e-stop. Motor output remains `/controller/cmd_vel` through that adapter.

ROS lateral/yaw lane corrections are outside this scalar certificate. They still
need end-to-end testing and a model-error bound. No new hardware safety claim is
made by this integration.

## Run locally

From the repository root:

```bash
.venv/bin/python -m pytest -q -rx tests/test_cbf_integration.py tests/test_ros_bridge.py
.venv/bin/python -m fastsim.run --scenario intersection_4 --variant full \
  --param 'cbf.backend="lane_qp"' --seed 3
.venv/bin/python -m fastsim.validate_cbf --seeds 0 1 2 \
  --out results/cbf_integration.json
```

The validation command returns **1** if any safety or completion gate fails.
Its JSON report includes every run, fallbacks, collisions, clearance violations,
region exclusion, and completion. Exit 1 is the current expected readiness
result, not a successful validation. Generated reports are ignored by Git.

The ROS simulation launch accepts `cbf_backend:=lane_qp` for reproducing the
candidate after building and sourcing `coord_ros` in Humble:

```bash
ros2 launch coord_ros sim.launch.py scenario:=intersection_4 cbf_backend:=lane_qp
```

This ROS launch has not been executed in the current workspace; ROS is absent.
Leaving `cbf_backend` empty uses the shared config, currently `legacy`.

## Evidence and readiness

The table below records the initial integration, before the CBF investigation.
See [CBF_INVESTIGATION.md](CBF_INVESTIGATION.md) for the corrected math, updated
comparison, and a correction to the earlier lease-expiry explanation.

Comparison: four scenarios (`intersection_4`, `intersection_N`, `corridor_2`,
`merge_2`), seeds 0–2, full coordination, with clean messages and with
`lognormal:0.1,0.3` delay plus `ge:0.006,0.3` loss. Total: 48 runs.

| Backend | Runs | Collisions / clearance failures | Region exclusion failures | Completion failures |
|---|---:|---:|---:|---:|
| `legacy` | 24 | 0 | 0 | 0 |
| `lane_qp` | 24 | 0 | 1 | 9 |

All 12 clean-message candidate runs complete. Delayed candidate runs stall in
the intersection/corridor cases. In the reference-encounter replay of
`intersection_N`, seed 1, a grant expires just before physical entry. Commands
already in flight carry the car into the region after it returns to waiting.
Another car is granted permission before that late entry and later enters too.
The earlier explanation that an INSIDE occupant was evicted on lease expiry was
incorrect. A strict expected-failure test freezes the original encounter equation
to preserve this integration stimulus for the scheduler owner.

After the CBF correction, the same 48-run comparison has no collisions,
clearance failures, or exclusion failures, but nine candidate completion failures
remain. This does not establish that the scheduler issue is resolved.

A 1,000-call, two-peer desktop sample measured median 0.039 ms and p95 0.045 ms
for the candidate. This is not a Jetson benchmark or full ROS control-loop timing.

The full regression run passed 415 tests. Subsequent targeted checks include
the strict expected-failure exclusion regression and config/timestamp checks.
Python syntax and Git whitespace checks passed. ROS execution and hardware
testing remain unverified.

## Next steps and acceptance gates

1. **CBF-01: restore delayed-case progress.** Investigate infeasible encounter
   rows when lane motion cannot move away from a stopped crossing peer. Check
   the velocity uncertainty and shared-responsibility assumptions against the
   lane model; do not lower measured bounds just to pass. Require all comparison
   cases to complete without sacrificing clearance or exclusion.
2. **CBF-02: resolved for the recorded regression (November 19).**
   Discovery wait, reported occupancy and conservative commitment are applied.
   The original reference replay remains a normal regression. Retain the
   stopping-envelope and delivery assumptions; see INTERFACES.md.
3. **CBF-03: broaden validation before promotion.** Add sustained losses, clock
   steps, missing own-state data, and more seeds to the comparison. Reproduce
   through ROS simulation in Humble. Verify zero-command faults, recovery,
   lateral/yaw tracking, diagnostics, and Jetson control-loop timing. Promote
   the default only after the safety and completion gates pass.
4. **CBF-04: calibrated JetAuto plus ghosts.** Use TF/localization-derived
   measured motion, not command-echo `/odom`. Reconcile the November 8 measured
   bounds with fresh brake tests. The archive's brake analyzer must reject
   missing deceleration/invalid logs before use. Begin at 0.2 m/s with the
   existing e-stop, then collect five consecutive clean runs, physical clearance
   measurements, bags, and video.
5. **CBF-05: Isaac and final results.** Use the same controller/config, compare
   against the baseline with delay/loss ablations, and update the methods and
   throughput results with measured parameters.

The GTSAM experiment remains separate. Its odometry has no estimated velocity
and must not be substituted as a complete CBF state source without a validated
velocity adapter and frame alignment.
