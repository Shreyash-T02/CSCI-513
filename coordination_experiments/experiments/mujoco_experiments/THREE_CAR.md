# Three cars, four closed-loop MuJoCo scenes

Current resume point and outstanding work: [session handoff](../../SESSION_HANDOFF.md).

The four synthetic scenes now run the actual `coord_core.Agent` CBF/scheduler,
through the ROS-free `AgentRunner` used by our ROS node, against MuJoCo physics.
**All three cars are currently simulated. Car 0 is the future physical-car slot.**
There is no ROS connection or motor-command publisher in this runner.

The default robot appearance now uses the URDF/STL assets in this workspace's
`Robot_Description files/Shaili's_Robot`. That package identifies the model as
JetAcker. See [ROBOT_MODEL.md](ROBOT_MODEL.md) for exactly what was imported.
No assets from the AME505 repository are used.

## Run and view

From the repository root, using the isolated environment described in README.md:

```bash
cd mujoco_experiments
.venv/bin/python run_scenarios.py --scene intersection --backend legacy --viewer
```

Choose `corridor`, `intersection`, `hard_brake`, or `delay_window`. The viewer
runs in real time and needs a desktop display. Interactive GUI operation has
not been tested in this workspace; the same models and runner were exercised
headlessly and rendered with EGL.

Run all four and generate a labelled overview GIF/PNG:

```bash
.venv/bin/python run_scenarios.py --scene all --backend legacy --render
.venv/bin/python run_scenarios.py --scene all --backend lane_qp --render
```

Both commands currently exit **1** because some experiment gates fail. They still
run every scene and save every result. Exit 1 here means a recorded failed test,
not that no simulation was performed. No default controller settings are changed.

Network overrides use the existing channel syntax:

```bash
.venv/bin/python run_scenarios.py --scene intersection --backend lane_qp \
  --delay lognormal:0.1,0.3 --loss ge:0.006,0.3 --seed 3
```

`--seconds 10` creates a shorter run; it will not count as a pass unless the case
has actually met its objective. `--variant` supports `full`, `cbf_only`,
`cbf_no_margin`, and `fifo_only` for controlled comparisons. The default is `full`.

## The scenes

| Scene | Three-car arrangement | Required objective |
|---|---|---|
| Corridor | Car 0 and Car 2 queue eastbound; Car 1 approaches westbound. A central bottleneck has physical side walls. | All three clear the shared region, reach their distinct goals, and settle. |
| Intersection | Three approaches to a four-way junction. | All three cross, reach their goals, and settle. |
| Sudden braking | Car 0 leads Cars 1 and 2 along a straight route. At 8 s it receives a zero-speed hard-stop command. | The leader must actually be moving at the event; all three then stop for at least one second while retaining clearance. |
| Delay window | Three nearly simultaneous region requests; default V2V delay is 150 ms. | Actual first-request times must be within the delay window, and all three must finish. |

These are three-car adaptations of the controls handoff's a–d scenarios. They
are not byte-identical reproductions of its original trajectories/dynamics. The
original two-car cases and existing FastSim results remain separate evidence.

All cars start outside the request horizon so peer-state discovery can occur
before contention. The report checks that both peers were discovered before
each car's first request. Initializing vehicles already in the approach region
can expose the scheduler's unknown-membership startup issue; this runner does
not silently seed agents with peer truth or modify the scheduler to hide it.

## What is connected

```text
Each car's own MuJoCo pose/velocity
    -> AgentRunner -> coord_core.Agent
                         -> peer table + scheduler + selected CBF
    -> body-frame velocity command
    -> command-delay queue -> MuJoCo velocity actuators

Agent outbox -> existing delayed/lossy Channel -> other agents' inboxes
```

Controllers see only their own state and received messages. Shared paths and
regions are public map information. The evaluator separately reads all bodies
to measure clearance, contacts and shared-region occupancy. The tests verify
that dropping every message leaves each agent's peer table empty.

The scene definitions are in `scenarios/*.yaml`, loaded through the shared
FastSim scenario loader. `coord_scene.py` builds the scene; `coord_runner.py`
connects the plant to the existing agents; `run_scenarios.py` runs, logs and renders.

Each base has planar X/Y/yaw joints, a collision disc matching the configured
radius, bounded velocity actuators, and Shaili's URDF mesh visuals. Source joint
origins are composed at zero pan/steering angles. Source inertia and wheel/steering
dynamics are not imported. `--robot-model primitive` restores the earlier visual
proxy for comparison. Physical
commands are delayed by `vehicle.t_act`. The finite servo response is additional
plant dynamics and has not been calibrated against the robot. Mass/inertia and
gains are provisional. This is not a roller-contact or wheel-slip model.

## Results and gates

The evaluator samples separation and occupancy every physics step (5 ms),
not just when rendering. All cars, including parked cars that have finished,
remain physical bodies and remain included in clearance checks.

A pass requires finite state, no physical contacts, no bounding-disc clearance
violations, no shared-region overlap, successful peer discovery and the scene's
objective. Required body clearance is `cbf.d_min` (currently 0.30 m). A no-collision
result with a smaller gap is still a failed clearance test.

Observed with seed 3, default scene networks and the shared configuration:

| Scene | Legacy baseline | Experimental `lane_qp` |
|---|---|---|
| Corridor | PASS; clearance margin +0.145 m | PASS; +0.187 m |
| Intersection | PASS; +0.100 m | FAIL: stalls; +0.177 m |
| Sudden braking | FAIL: minimum body gap 0.245 m, below the required 0.300 m | PASS; clearance margin +0.072 m |
| Delayed requests | PASS; +0.100 m | FAIL: stalls; +0.518 m |

There were no physical contacts or shared-region overlaps in these eight runs.
The delay-window first requests were 50 ms apart, within the 150 ms network
window. These results are limited to these configurations and do not certify
hardware performance. The baseline braking miss needs investigation of the
controller/plant mismatch; the candidate's intersection stalls remain open.

Each scene writes an ignored directory under `results/three_car/<backend>/<scene>/`:

- `scene.xml`: exact generated MuJoCo model.
- `summary.json`: gates, measured metrics, network settings, controller parameters,
  event evidence and explicit `hardware_connected: false`.
- `trajectory.csv`: actual per-car states, computed CBF acceleration, commanded
  acceleration, hard-brake override flag, commands, and CBF/lock statuses.
- `replay_states.npz`: sampled MuJoCo positions and times used for visualization.
- `preview.png`, `preview.gif`: available with `--render`.

The combined `<backend>_four_scenes.gif` normalizes progress across its four
panels for a compact overview; each panel displays its own simulation clock.
It is not a single synchronized four-scene experiment. Captions show the final
PASS/FAIL outcome rather than presenting stalled runs as successes.

## Validation

```bash
.venv/bin/python -m unittest discover -s . -p 'test_*.py' -v
```

Sixteen tests cover all four model/controller connections, deterministic
closed-loop trajectories, delayed command application, message-loss isolation,
real contention timing, discovery preconditions, hard-brake response, failed-verdict handling, and the
existing geometry import/collision checks. They also verify all three cars have
the actual mesh assets and that changing appearance preserves the planar physics.
No real robot was commanded.

## Moving to one real car and two simulated cars

The next milestone is a ROS Humble adapter, not a command-line switch that is
already implemented. Its required behavior is:

1. Run the Car 0 agent and hardware adapter on the JetAuto using measured
   localization-derived state, not command-echo odometry.
2. Replace simulated Car 0 dynamics with a visual pose follower. It must not
   generate its own independent motion or a second Car 0 controller.
3. Run Cars 1 and 2 in MuJoCo and exchange the existing `coord_msgs` state/lock
   messages over ROS. Preserve measurement timestamps and unique IDs.
4. Align the real arena frame to the scene. Use wall time with clock sync and
   real-time pacing. Apply the hardware watchdog/e-stop if the simulator or
   communication stream stalls.
5. Reproduce the four tests in all-simulation ROS mode before any hardware run.
   Resolve the braking clearance and candidate-stall failures first.

A real USC map still needs to be obtained and imported. Until then these are
explicitly synthetic layouts. A campus reconstruction also does not determine
whether the real test area's obstacles and drivable routes match it; that frame
and route calibration is part of HIL bring-up.
