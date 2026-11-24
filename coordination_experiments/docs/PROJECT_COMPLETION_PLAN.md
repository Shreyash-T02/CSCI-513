# Completion plan: one physical car plus two simulated cars

Status date: **November 24, 2026**. This is the plan from the current local
workspace to the final demonstration, experiments and submission.

## 1. Deliverable and scope

The final system has physical **Car 0**, simulated **Cars 1 and 2**, three local
coordination/controller agents, and bidirectional state/lock messages. All cars
share one coordinate frame, physical units, scenario version and compatible
clock domain. The viewer shows the physical car from measured localization.

The user reports that teammates already have ROS, localization and calibration
ready. Reuse those components and their evidence. Our work is compatibility,
controller/hybrid integration, validation and experiments; no new localization
algorithm, SLAM stack or routine recalibration is planned. Revisit a supplied
component only if its verified interface or bounds do not meet this integration.

All work stays inside `coordination_experiments/` or its separately installed
overlay on the test machines. Preserve the original team project. Demonstrations
must use features already present in the supplied campus map, with no invented
roads, corridor walls or pullouts. Keep the supplied 1:10 profile and full-scale
profile explicit. Do not shrink cars or lower safety bounds to obtain a pass.
GPU selection is automatic; retain full rendering quality.

Isaac migration, a replacement localization stack, new perception algorithms,
additional physical cars and a general solution for arbitrary Cartesian traffic
are outside the critical path unless the course rubric explicitly requires them.
The point cloud remains part of the map, alignment and evidence; it is not
currently a live obstacle-avoidance input to the CBF.

## 2. Current baseline and gaps

| Component | Evidence/status | Remaining work |
|---|---|---|
| Map, point clouds, cameras, labels, HUD | Working, self-contained | Preserve in hybrid mode |
| GPU selection | Actual RTX 5080 context verified; portable selection tests pass | Teammates run graphics diagnostic |
| Scaled intersection and delayed requests | 3/3 complete under explicit lane contract in tested runs | ROS parity and wider validation |
| Braking | Passes using the existing Cartesian controller | Preserve model and integrate test event appropriately |
| Scaled merge | No validated configuration | Find real mapped location and validate |
| Single-lane corridor | Candidate evidence only | Verify passability, exclusivity and staging |
| Scheduler commit/discovery fixes | Integrated and regression-checked | Carry same version into ROS deployment |
| Generic Cartesian CBF-01 | Still open | Do not claim it solved; decide whether final scope requires it |
| Teammates' ROS/localization/calibration | User reports ready | Receive exact interfaces/configuration and verify compatibility |
| ROS campus lane-model activation | Not implemented | Add explicit scenario/contract parity |
| One-real/two-ghost campus runner | Not implemented | External measured Car 0, two wall-clock ghosts and relay |
| Hardware experiments | Not yet executed here | Bring-up, supervised trials and recorded results |

Code review matters here: `coord_ros/agent_node.py` currently constructs an Agent
without the new public-route context. The HIL launch does not yet expose the
complete campus/backend/contract selection. `MuJoCoExperiment` currently
integrates all three cars. A successful all-simulated campus run therefore does
not establish that the same controller is running on the robot.

Historical HIL documents mention older topic inventories, hardware status and
Isaac. Use the teammates' current handoff to establish live facts rather than
treating those historical notes as current deployment evidence.

## 3. Phase 0 — freeze and share the tested baseline

**Owner:** us. **Budget:** about half a focused day.

1. Review the currently uncommitted mapped-route, scoped controller and GPU work.
2. Run the appropriate regression suites and integrity checks; retain known
   failures and the controller limitations in the report.
3. Commit and publish a reviewed baseline when authorized. Record commit IDs for
   both the coordination workspace and teammates' supplied stack.
4. Agree with the team on required cases: intersection, delayed requests,
   braking, merge and corridor; identify any rubric-specific requirements.
5. Agree which controller/model is being evaluated per case. The route-aware
   backup model differs from the original derivative CBF. If the rubric requires
   one general controller for all cases, that unification is a prerequisite,
   not a claim supplied by the existing scoped results.
6. Assign a hardware operator, integration owner and experiment recorder, and
   reserve robot-access sessions.

**Outputs:** reproducible baseline tag/commit, requirements checklist, controller
scope statement and hardware-session schedule.

**Exit gate:** another teammate can install this exact version, identify their
graphics renderer and reproduce the passing all-simulated intersection.

## 4. Phase 1 — consume the existing robot handoff

**Owners:** us plus the hardware/localization teammates.
**Budget:** half to one focused day plus a short read-only robot session.

Collect the existing launch commands/configuration, not a new implementation:

| Required fact | Why it matters |
|---|---|
| Robot model and drive type | Confirm actual footprint and command semantics |
| ROS distribution, Python, OS and installed workspace versions | Build/import compatibility |
| Localization topic or TF chain, message type and frame IDs | Correct physical pose source |
| Measured velocity source and its timestamps | Avoid treating command-echo odometry as actual motion |
| Native motor command topic and authorized command owner | One active control publisher |
| Existing e-stop/watchdog interface | Verify interruption behavior |
| Provided map/arena transform and calibration residuals | Register physical pose to campus coordinates |
| Provided footprint, speed, acceleration, braking and delay bounds | Validate the controller's assumptions |
| Pose/tracking errors, update rate and latency | Check the configured transfer/error allowances |
| Network/DDS settings and clock synchronization | Correct discovery, QoS and message ages |
| Available operating area and localization coverage | Fit the real car's complete route and stopping space |

Resolve scale explicitly: simulated campus coordinates are source metres ×0.1.
Robot localization remains in physical metres. Use the supplied calibration and
a verified rigid registration to align the physical route; do not multiply the
robot pose or footprint by 0.1 again. Only Car 0's route and stopping area need
physical floor space, not the entire 111×92 m campus. Its current through-route
is approximately 12 m long. If it does not fit, select or clip existing mapped
segments while retaining staging/stopping requirements, then rerun validation.

The current lane contract uses `transfer_eps=0.02 m`. Historical HIL notes mention
a 5 cm alignment criterion; that is not automatically compatible with a 2 cm
allowance. Check the supplied combined localization, registration and tracking
error. If it exceeds the current allowance, increase/model the bound honestly
and rerun the experiments; do not hide the discrepancy or reduce the measured
error. Do not redo calibration if the supplied evidence already suffices.

**Outputs:** an interface/configuration sheet and an explicit compatibility-gap
list, with supplied calibration evidence linked.

**Exit gate:** one authoritative coordinate/time/command contract, with every
required input available and the operating area confirmed.

## 5. Phase 2 — complete the remaining mapped experiments

**Owner:** us. **Budget:** one to three focused days. Can overlap Phase 3.

### Merge

Find an existing junction with sufficient width for both approaches, the shared
exit, unchanged footprints and required clearance. Derive routes from source
geometry, check parked goals, and preflight complete vehicle sweeps against
buildings/trees and represented road surfaces. Validate admission geometry and
the selected controller under actual approach contention. Do not automatically
enable the route-aware model on a new case before it passes.

### Corridor

Use existing probe/map tools to find a passage one car can traverse while two
cannot safely pass. Verify both ends have real waiting and exit space. State
whether exclusivity is due to collidable obstacles or represented road
boundaries; do not describe a painted/path boundary as a physical wall. Check
queued arrival, opposite directions, release after the whole body exits and
grant retention for a car stopped inside. Add no artificial obstacles.

If the supplied map cannot support the required interpretation of a corridor,
raise that limitation early with source evidence and agree the experiment's
acceptable definition. Do not silently substitute a fabricated scenario.

### Preserve the other cases

Retain the passing intersection/delay geometry and the working braking model.
Keep experimental stop markers distinct from stop signs actually in the map.
Preserve point clouds and visual quality throughout.

**Outputs:** source-derived configurations, site evidence, route preflight,
controller comparison and actual pass/fail results for each required case.

**Exit gate:** every required experiment has an executable, geometrically valid
map configuration and an agreed controller; any unresolved case is explicit.

## 6. Phase 3 — implement ROS and hybrid parity

**Owner:** us; teammates provide the running robot stack.
**Budget:** two to three focused days after the interface handoff.

1. Package the approved local controller version in an isolated ROS overlay.
   Check import paths so nodes do not accidentally use the restored parent core
   or a stale installed snapshot. Reconcile the separately frozen campus/core
   runtimes explicitly.
2. Make ROS load the same campus scenario, parameters, public routes and motion
   contract as the validated simulation. Expose backend/contract selection in
   launch and diagnostics. Add parity tests against direct Agent execution.
3. Connect the existing measured localization/velocity feed through a small
   adapter into the canonical Car 0 state interface, preserving measurement
   timestamps. Reuse the team's TF/calibration/velocity adapter where suitable.
4. Connect controller commands to their existing command adapter with one motor
   command owner. The real actuator already has delay: do not add the ghost's
   simulated actuation queue to the physical robot a second time.
5. Add hybrid mode: Car 0 is an external measured body. Do not integrate it as a
   simulated car, overwrite its measured pose with path truth, or snap it onto
   the lane for evaluation. Its digital twin follows received measurements.
6. Keep Cars 1 and 2 as simulated dynamics and run each controller through the
   same message boundaries. Route all state/lock messages in both directions;
   no ghost may consult the real car's true state outside received messages.
7. Keep all participants on the agreed wall-clock domain for HIL. Simulation
   time, wall time and monotonic watchdog time have distinct roles; do not
   compare message stamps from different domains.
8. Decouple visualization from live control/ghost timing. A stalled window must
   not pause the physical controller or make ghosts freeze or fast-forward
   silently. Detect a missed timing budget and apply the agreed stop/recovery
   behavior.
9. Record actual message paths. Do not add latency twice or rewrite delayed
   measurement stamps as fresh. Where fair link comparisons require it, replay
   a real measured link trace for ghost↔ghost traffic; otherwise label local
   and Wi-Fi link conditions separately.
10. Build a one-command launch/stop procedure with real-motor output disabled
    by default for dry runs. Check what ships in the isolated workspace rather
    than assuming every helper named in old HIL docs is installed.

**Outputs:** reproducible ROS build, real-state adapter, two-ghost runner, relay,
observer-only viewer and experiment recorder.

**Exit gate:** all three cars run through ROS with identical model/configuration
selection; a physical-state replay drives Car 0 without simulated integration.
No motor movement is required to pass this gate.

## 7. Phase 4 — validation before moving the robot

**Owner:** us. **Budget:** one to two focused days plus batch-compute time.

Start with all three cars simulated through the ROS path. Compare decisions and
outcomes with the direct simulation for the same inputs. Measure startup,
discovery, arbitration, complete-body release, grant commitment and stale-input
behavior. Test unavailable own state, UNKNOWN peers, lost/reordered messages,
relay restart and clock discrepancies using controlled test inputs.

For each approved case, establish a baseline matrix with at least ten seeds and
the relevant clean, 150 ms, variable-delay, independent-loss and burst-loss
profiles. Keep the original seed 1 regression and the existing Cartesian
reference. Use measured replay profiles only when a real trace is available.
Log the full model identity: different per-case controllers must not be combined
under a claim that one general CBF passed everything.

For normal operating profiles, require completion, required clearance, no
contacts, no shared-region overlap and no surface departures. For intentionally
invalid/stale-input tests, require correct stopping and controlled recovery;
do not require the car to continue during an active communication failure.
Investigate fallback ticks and initial backup-set validity separately from
observed clearance. Infeasible full braking is not a valid safety certificate.

Measure localization-to-command latency, network age, controller solve time,
loop jitter, tracking error and real-time factor. The configured controller is
20 Hz, so check the full 50 ms loop budget, including tail latency. Measure on
the actual deployment computer/Jetson. Optimize implementation or revise the
deployment design if necessary; do not quietly lower rates or uncertainty
bounds to obtain a pass.

**Outputs:** automated acceptance report, complete run matrix, latency/error
distributions and an explicit unresolved-issues list.

**Exit gate:** no unexplained safety failures in the approved simulation/ROS
matrix, understood fallback behavior, and compatible measured timing/error
bounds. Model or configuration changes invalidate affected previous results.

## 8. Phase 5 — first robot session: read-only, then Car 0 alone

**Owners:** us and the hardware operator. **Budget:** one scheduled lab session.

Begin by receiving real pose, measured speed, timestamps and diagnostics with
motor output disabled. Verify frame alignment, fresh data and two-way messaging.
Display the physical robot's measured twin in the unchanged campus view.

Then verify the existing e-stop, watchdog, stale-pose stop and command ownership.
Use the team's approved low-speed operating profile within the supplied
calibration range. Match desired speed and ETA assumptions to that profile;
an actuator speed cap alone is not a complete low-speed experiment setup.

Run Car 0 alone along the mapped route, then verify approach/stop-line behavior
and endpoint stopping. Compare observed tracking, braking and command-response
timing with the supplied bounds. This is a compatibility validation, not a new
calibration campaign unless a mismatch is found.

**Outputs:** stationary/dry-run and low-speed bags, tracking overlay, verified
stop behavior and notes on any bound/interface discrepancy.

**Exit gate:** reliable measured state and controlled stopping with errors inside
the approved model allowances. Do not progress while a bound mismatch is open.

## 9. Phase 6 — one real car plus two ghosts

**Owners:** us and the hardware operator. **Budget:** one or two lab sessions.

1. Run Car 0 with one approaching ghost, first without contention, then with
   the ghost taking priority. Verify the real car waits and resumes correctly.
2. Add the second ghost. Verify all three participate in ACK/grant/release and
   that state and commands are exchanged on the intended network paths.
3. Perform normal-priority and changed-arrival-order intersection trials.
4. Verify a car stopped inside retains its grant; the next car must not enter
   on a lease timeout or extrapolated departure.
5. Apply the approved delayed/lost-message profiles gradually. Verify stopping
   on stale data and recovery after fresh data returns. Keep impairment at one
   documented point per link and restore the normal configuration after runs.
6. Replay synchronized logs to evaluate real/ghost separation and region
   occupancy. A ghost cannot make physical contact; label this clearance as
   registered localization-to-simulation separation, including its uncertainty.

**Outputs:** complete hybrid runs with synchronized records and a repeatable
launch/reset procedure.

**Exit gate:** at least five consecutive clean hybrid intersection runs with
correct completion, admission and clearance, plus successful documented
stop/recovery trials. Five runs are an integration milestone, not statistical
proof of safety.

## 10. Phase 7 — final experiment campaign

**Owners:** us, with joint hardware access. **Budget:** one to two capture
sessions plus one to two focused analysis days.

Run the agreed required cases: intersection, delayed requests, braking, merge
and corridor. Use the same approved source-derived configurations and operating
profiles in all-simulated and hybrid runs. For braking, choose the event so that
the moving-leader condition and the physical robot's role are meaningful; a
hard-coded simulated override is not evidence of a real measured brake event.

Record at least five repeat runs per required baseline hardware condition, and
delay/loss conditions appropriate to available lab time. Freeze the run matrix
before capture; do not retain only successful videos. Record failed runs,
fallbacks and exclusions with their reasons. Compare model variants only under
matched geometry, speeds, delays, seeds where applicable and evaluation rules.

For every run, retain commit/configuration/model IDs, provided calibration
version, real-car ID, source timestamps, clock offset, network trace, commands,
CBF/lock diagnostics, real localization and ghost states. Report completion,
minimum estimated body gap with error allowance, overlap, tracking error,
stop response, fallback count, time to clear and latency/solve-time tails.

**Outputs:** indexed bags/logs, reproducible analysis, complete result tables,
plots and representative videos showing map context and live status.

**Exit gate:** every required claim has traceable data; failures and remaining
scope restrictions are included. No claim of arbitrary XY safety, active
point-cloud obstacle avoidance or a general CBF fix without corresponding work.

## 11. Phase 8 — release, report and demonstration rehearsal

**Owner:** us; teammates review their supplied interfaces/evidence.
**Budget:** one to two focused days.

Produce a final README with install, graphics diagnostic, simulation, ROS build,
hybrid launch, stop/reset and result-reproduction instructions. Document the
architecture and real/ghost boundary, map provenance, frame/clock conventions,
controller/model equations and assumptions, supplied calibration and test
limits. Separate current results from historical snapshots.

Package source, versioned configuration, analysis scripts and a results index.
Store large logs/video with stable references/checksums as appropriate. Retain
map attribution and preserve original team files. Verify that a clean checkout
on a teammate's machine uses the intended controller and renderer.

Rehearse the complete demonstration from clean startup, including reset and
stop/recovery. Prepare an all-simulated recording as a clearly labelled backup
if the physical robot or network is unavailable during presentation; do not
present recorded/simulated behavior as a live hardware run.

**Exit gate:** reviewed release tag, reproducible results, completed report,
videos/slides and a successful end-to-end rehearsal.

## 12. Work ordering, ownership and budget

Critical path:

```text
baseline + scope → robot interface contract → ROS/hybrid parity
→ pre-motion validation → Car 0 alone → Car 0 + ghosts
→ required experiment campaign → final release
```

Mapped merge/corridor selection and report scaffolding can proceed while the
hardware team supplies interfaces or robot access. Batch simulation can run
while planning lab sessions. Visualization polish and simulator migrations
must not delay the control/integration critical path.

Suggested ownership:

| Area | Primary owner | Joint input |
|---|---|---|
| Controller, routes, hybrid runtime, analysis | Us | Technical review by coordination teammate |
| Existing ROS/localization/calibration exports | Hardware/localization teammates | Us verifies compatibility |
| Physical operation, e-stop and supervised trials | Hardware operator | Us runs coordination and records data |
| Experiment matrix and model assumptions | Us and team together | Course/rubric requirements |
| Final evidence and submission | Us, with teammate review | Everyone's versioned contributions |

Planning allowance: **about 8–12 focused working days and 3–5 scheduled robot
sessions, with some overlap**, followed by contingency if controller or
interface assumptions fail. These are effort estimates, not a completion-date
promise; revise after Phase 1 and the first ROS parity run. The initial
1–3-session bring-up estimate covers initial integration only, not the entire
experiment campaign, merge/corridor work and final submission.

The principal uncertainties are the ROS/controller parity gap, available physical
route space, lane-error compatibility, deployment timing and a defensible mapped
corridor. Existing localization/ROS readiness removes substantial setup work but
does not establish those end-to-end properties.

## 13. Completion checklist

- [ ] Reviewed shared baseline and agreed controller/experiment scope.
- [ ] Supplied robot interfaces, frames, clocks and calibration verified compatible.
- [ ] Same approved controller and scenario active in simulation and ROS.
- [ ] Measured external Car 0; exactly two simulated ghosts; no duplicate dynamics.
- [ ] Required mapped cases implemented and validated, including merge/corridor.
- [ ] Normal, stale-input and communication-fault behavior tested and recorded.
- [ ] Repeated one-real/two-ghost runs meet the agreed measured acceptance gates.
- [ ] Complete experiment records, analysis, failures and limitations retained.
- [ ] Fresh-checkout reproduction, final report, videos and release rehearsal pass.

This plan schedules future work. It does not mark hardware integration complete,
authorize unattended robot movement, or record approval of unvalidated controller
contracts. No robot commands were sent while preparing it.
