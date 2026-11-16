# Session handoff — November 14, 2026

## Resume here

The active work is the three-car/four-scene MuJoCo coordination experiment.
The user wants to resume next time. Their last request was the exact command
for the corridor scene:

```bash
cd /home/thorats/CSCI-513/mujoco_experiments
.venv/bin/python run_scenarios.py --scene corridor --backend lane_qp --viewer
```

The next controls task is to fix the experimental CBF's intersection and
delayed-request stalls without lowering measured uncertainty bounds. Preserve
the separate scheduler investigation and do not claim the controller is ready
for hardware.

## User objective and preferences

- One map, three cars: ultimately one physical JetAuto (Car 0) and two simulated
  cars (Cars 1 and 2). First milestone is all three simulated in MuJoCo.
- Four scenes: corridor, intersection, sudden braking, and near-simultaneous
  shared-region requests with communication delay.
- Use the robot assets in **this CSCI-513 workspace's**
  `Robot_Description files/Shaili's_Robot`. The user explicitly redirected us
  away from using the AME505 repository for robot assets.
- Keep explanations simple. No ChatGPT coauthor attribution on commits.
- No current request to commit or push the CBF/MuJoCo work.

## What is implemented

### CBF integration

- `coord_core/cbf/barriers.py`: original following/encounter equations plus a
  corrected robust encounter row. The original row is retained for reproduction.
- `coord_core/cbf/lane.py`: XY rows constrained to forward lane acceleration
  before solving; exact scalar interval QP; existing discrete peer/stop-line
  guards; nonreversing speed bound; explicit infeasibility/uncertainty diagnostics.
- `cbf.backend`: `legacy` (still default) or experimental `lane_qp`.
- PeerTable owns position prediction and position uncertainty; Agent owns ego
  command-in-flight prediction. Do not extrapolate positions a second time.
- Advertised acceleration-magnitude bounds are separate from braking capability.
  The candidate still assumes homogeneous peer braking/transfer parameters.
- Unknown/future peers brake conservatively. ROS input checks preserve measured
  odometry stamps and stop on stale/future own-state data.
- `fastsim/validate_cbf.py` compares backends; `fastsim/investigate_cbf.py`
  captures blocking rows, state snapshots, and lock transitions.
- Details: `docs/CBF_INTEGRATION.md`, `docs/CBF_INVESTIGATION.md`.

### MuJoCo

Separate Python 3.10 environment: `mujoco_experiments/.venv`.
MuJoCo 3.17.0, NumPy 1.26.4 and dependencies are pinned in requirements files.
EGL headless rendering works. A desktop GUI has not been exercised here.

- `scenarios/*.yaml`: all four scenes, exactly three cars each.
- `coord_scene.py`: constructs the synthetic map and three-car model.
- `coord_runner.py`: actual `coord_core.Agent` + ROS-free `AgentRunner`, existing
  delay/loss Channel, physical command-delay queues, MuJoCo velocity actuators.
- Each controller gets only its own state plus received messages. The evaluator
  separately measures physical separation, contacts, occupancy and completion.
- `run_scenarios.py`: viewer, headless runs, per-scene and four-panel previews,
  CSV trajectories, JSON results, exact scene XML and replay positions.
- `urdf_visuals.py`: reads the local Shaili chassis visual/joint graph and loads
  its nine STL meshes at zero joint angles. No ROS/Xacro engine required for the
  selected numeric visual origins. Camera pan/steering are not actuated.
- The source package calls this robot **JetAcker**, not JetAuto. State this
  accurately: Shaili's URDF visuals on the planar holonomic test plant. Appearance
  does not validate the real JetAuto's wheel/slip dynamics or sensor calibration.
- All three cars now use these meshes by default. `--robot-model primitive`
  restores the earlier proxy. No original robot-description files were changed.
- `run_scene.py` is the **older two-car geometry-only prototype** and still uses
  primitives/scripted motion. Use `run_scenarios.py` for the current work.
- `import_scene.py`: PLY/NPZ/OBJ/STL and ASCII/uncompressed binary PCD importer;
  simplified surface voxels, assumed flat ground, explicit provenance sidecar.
- `inspect_recording.py`: inspects complete ROS 1 bag chunks in bounded samples
  and verifies the complete topic inventory against header connection counts.

## Current MuJoCo results

Seed 3, default per-scene networks; desired body clearance is 0.30 m.

| Scene | Legacy | Experimental lane_qp |
|---|---|---|
| Corridor | PASS | PASS |
| Intersection | PASS | FAIL: stalls |
| Sudden braking | FAIL: body gap 0.245 m < 0.300 m | PASS |
| Delayed requests | PASS | FAIL: stalls |

No physical contacts or shared-region overlaps occurred in these eight runs.
Both backends' batch commands intentionally exit 1 because some gates fail.
The braking scene passes by stopping, not by reaching every route endpoint.
The delayed-request scene checks actual request timing; observed span 50 ms
within the configured 150 ms delay window.

The last update changed visuals only; tests verify identical planar trajectories
and masses with mesh versus primitive appearance. All eight results remained
unchanged after using Shaili's meshes.

Validation: **16 MuJoCo tests pass**. Prior full main-repository regression was
425 passing tests plus one strict expected failure for the reference scheduler
reproducer; the full suite was not rerun for the visual-only update.
Syntax/dependency/whitespace checks passed.

## Commands

From `/home/thorats/CSCI-513/mujoco_experiments`:

```bash
.venv/bin/python run_scenarios.py --scene corridor --backend lane_qp --viewer
.venv/bin/python run_scenarios.py --scene intersection --backend lane_qp --viewer
.venv/bin/python run_scenarios.py --scene all --backend legacy --render
.venv/bin/python run_scenarios.py --scene all --backend lane_qp --render
.venv/bin/python -m unittest discover -s . -p 'test_*.py' -v
```

Generated/ignored outputs:

- `mujoco_experiments/results/three_car/{legacy,lane_qp}/<scene>/`
- `mujoco_experiments/results/three_car/{legacy,lane_qp}_summary.json`
- `mujoco_experiments/results/three_car/{legacy,lane_qp}_four_scenes.{png,gif}`
- `mujoco_experiments/results/shaili_model/closeup.png`

## Confirmed investigation findings

- The original delay adaptation could make the squared tangential velocity
  term negative by mixing adjusted radial speed with unadjusted total speed.
  `robust_encounter_row` fixes that and has sampled uncertainty-bound tests.
- A stopped car cannot obey a row requiring reverse motion. The candidate
  now reports that conflict explicitly; conservative uncertainty still causes
  stalled intersection runs. Do not soften constraints silently to make them pass.
- **Correction to an earlier explanation:** the reference exclusion failure is
  not eviction of an INSIDE occupant. In the archived encounter-row replay of
  `intersection_N`, seed 1, Car 2's grant expires at 16.55 s just before entry;
  Car 3 receives a grant at 16.60 s; commands in flight carry Car 2 inside at
  16.75 s while WAITING_ACKS; Car 3 enters at 19.65 s. The scheduler owner needs
  to protect the stopping envelope when withdrawing a grant before entry.
- The strict expected-failure test deliberately freezes the original encounter
  equation to retain this stimulus. Corrected sample runs avoiding the overlap
  do not establish that the scheduler issue is fixed. No protocol changes made.
- Source sensor `/odom` and `/odom_raw` echo commands on the recorded JetAuto.
  Real state must come from validated localization/TF and velocity estimation.

## Map and hardware limits

- All current scene geometry is synthetic, not a USC reconstruction.
- USCILab3D's processing repo has code/calibration/annotations but no tracked
  campus PCD/PLY/OBJ/STL map. The three accessible recording samples checked
  (March 27, June 15, December 22, 2023) have RGB/control and sometimes IMU,
  but no depth or point clouds; all header-declared connections were found.
  Details and precise URLs: `mujoco_experiments/DATA_SOURCES.md`.
- Need a registered map, or lidar recording plus poses/calibration, for a real
  campus environment. This does not block synthetic controller experiments.
- All three cars are simulated; no real Car 0 connection exists yet. A future
  Humble adapter must mirror the real car visually, avoid a duplicate controller,
  synchronize clocks/frames and pace MuJoCo in real time with watchdog handling.
- ROS is absent in this workspace; prior Docker access failed even escalated.
  Do not claim ROS/HIL execution or onboard installation has been validated.

## Git and prior GTSAM work

The current branch is `shreyash-dev`. Numerous CBF/ROS/doc files are modified;
`coord_core/cbf/`, investigation files, `gtsam_experiments/` and
`mujoco_experiments/` remain untracked. Preserve all session work. Nothing from
the CBF/MuJoCo integration has been staged, committed or pushed.

Earlier, a separate temporary checkout was used to publish only the GTSAM
experiment to `Nirmalworks/ame505-safety-inspection-robot`, branch
`gtsam-experiments`, commit `ffc929513923e23d616e777e2752288c28eaa253`.
That publication did not commit the local CSCI-513 work. GTSAM's old handoff is
in `gtsam_experiments/SESSION_HANDOFF.md`; it predates the current CBF/MuJoCo work.
GTSAM odometry has no estimated velocity and is not a complete CBF state source.

Key current guides: `mujoco_experiments/THREE_CAR.md`,
`mujoco_experiments/ROBOT_MODEL.md`, and `docs/CBF_INVESTIGATION.md`.
