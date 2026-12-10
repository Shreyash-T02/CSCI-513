# Safety Guarantees for Decentralized Vehicle Coordination

CSCI 513: Autonomous Cyber-Physical Systems, University of Southern California, Fall 2026.

Robot cars that share an intersection, a merge or a one-lane corridor must avoid collisions and
must not get stuck, without a traffic light or a central computer, while learning about each other
only through Wi-Fi messages that arrive late or not at all. Every car runs the same three-layer
stack:

1. **A discrete-time CBF safety filter** owns safety: a closed-form, one-step-exact stop-line
   barrier and one pairwise barrier per peer.
2. **A lease-based Ricart–Agrawala lock** owns liveness: a "virtual traffic light" per shared
   region, with no server, epoch fencing and leases that expire.
3. **A delay margin** `r(τ) = ½ ā τ²` joins the two: each peer is inflated by how far it could
   have moved since its last message, and a peer older than `τ_max` is treated as unknown.

| | |
|---|---|
| Final report | [`docs/report/CSCI513_Final_Report.pdf`](docs/report/CSCI513_Final_Report.pdf) (LaTeX source in [`docs/report/src/`](docs/report/src/)) |
| Demo video | [Google Drive](https://drive.google.com/file/d/1SN__InRt7zsEKMK-JCbive0bsf2J1Cm2/view?usp=drive_link) |
| Interactive explainer | [Play in the browser](https://nirmalworks.github.io/csci513-explainer/) (offline copy: [`docs/explainer/index.html`](docs/explainer/index.html)) |

**Team:** Dhairya Dharmen Shah, Nirmal Kumar Jagannathan, Purav Sanghavi, Shaili Hemangbhai
Gandhi, Shreyash Vijay Thorat, Sahit Reddy.

## Results at a glance

| Evidence | Result |
|---|---|
| Proofs (for the model) | One-step forward invariance of the stop-line barrier, with actuation delay; the delay bubble contains the true peer position; safe following under any delay, loss or silence |
| Exhaustive model check of the real lock code | Mutual exclusion and bounded liveness hold in all **398,791** reachable states (up to 3 cars, delays, losses, lease expiry) |
| 2,240 seeded simulations, delay up to 2 × `τ_max` | Full design: **0** collisions, **0** barrier violations, **0** deadlocks in 560 runs (95 % upper bound 0.68 %) |
| Ablations, same runs | Lock only collides (140 runs); barrier only deadlocks (420 runs); no delay margin breaks the safety gap (78 runs) |
| Cost of safety | Time to clear eight cars grows 25 % at 1 s of delay |
| 1,200 radio-blackout runs (all messages lost for 1 s to forever) | Full design: **0** unsafe runs; cars finish after a finite outage and stop and wait in a permanent one. Ablation with silent peers dead-reckoned without limit: 60 unsafe runs, 30 with collisions |
| Platforms | Same `coord_core` in `fastsim`, ROS 2 Humble, a MuJoCo twin of the Downey Way / Watt Way crossing, and a real Hiwonder JetAuto with projected ghost cars |

Section 6 of the report gives the details, and the limits: what is proved, what is model-checked
within bounds, and what is only supported by experiments.

## Repository layout

| Path | Contents |
|---|---|
| [`coord_core/`](coord_core/) | ROS-free core run by every platform: messages, peer table with dead reckoning, delay margin, nominal controller, CBF filter, lease lock (`lock/`) |
| [`fastsim/`](fastsim/) | Headless seeded simulator: delay/loss channels, path dynamics, scenarios, metrics, sweeps, bit-exact replay |
| [`verification/`](verification/) | `lockcheck.py`: explicit-state model checker that runs the real `LockClient` |
| [`ros2_ws/`](ros2_ws/) | ROS 2 Humble packages: `coord_msgs` and `coord_ros` (agent, relay, hardware adapter, launch files) |
| [`config/`](config/) | `params.yaml` (every tunable, with its source) and measured network traces |
| [`tests/`](tests/) | Unit, property-based and acceptance tests |
| [`docs/`](docs/) | Design documents, hardware measurements, results, the final report and the explainer |
| [`jetauto_toolkit/`](jetauto_toolkit/) | Robot-side scripts for the JetAuto: SLAM relay, dashboards, campus twin, host setup |
| [`jetauto_recordings/`](jetauto_recordings/) | Recorded robot sessions, fairness audit, dev logs |
| [`Robot_Description files/`](Robot_Description%20files/) | ROS 2 description packages (JetAcker, MentorPi) and a browser viewer ([`tools/`](tools/)) |

## Quick start

Python 3.10 or newer.

```bash
python -m venv .venv && . .venv/bin/activate      # Windows: .venv\Scripts\activate
pip install -e ".[test]"
pytest                                            # 400 tests; add -m "not slow" to skip acceptance
```

One scenario, all four variants side by side, with a plot in `results/plots/`:

```bash
python -m fastsim.run --scenario intersection_4 --variant all \
    --delay lognormal:0.1,0.3 --loss ge:0.006,0.3 --seed 3 --plot
```

Spec strings: delay `const:d`, `uniform:a,b`, `lognormal:p50,p95`, `trace:file`; loss `none`,
`bernoulli:p`, `ge:p,r` (Gilbert–Elliott), `trace:file`. Variants: `full`, `cbf_only`,
`cbf_no_margin`, `fifo_only`. Scenarios: `intersection_4`, `intersection_N`, `merge_2`,
`corridor_2`, `hil_cross_2`.

## Reproducing the results

```bash
# Sweeps behind Section 6 (results.parquet plus a parameter snapshot per folder)
python -m fastsim.run_sweep --name degradation  --out results --plot
python -m fastsim.run_sweep --name measured_net --out results
python -m fastsim.run_sweep --name loss         --out results
python -m fastsim.run_sweep --name tau_max      --out results
python -m fastsim.run_sweep --name blackout     --out results

# Every plotted table and quoted number of the report, from those folders
python docs/report/src/figure_sources/make_data.py results docs/report/src/data

# Replay any row bit for bit
python -m fastsim.replay results/degradation --row 372

# Exhaustive check of the lock (Table 2 of the report)
python -m verification.lockcheck --cars 2 --delay 3 --loss 2 --stalls 0
python -m verification.lockcheck --cars 2 --delay 2 --loss 2 --stalls 8
python -m verification.lockcheck --cars 3 --delay 1 --loss 1 --stalls 0
```

## ROS 2 and hardware

- Simulation in ROS 2: `ros2 launch coord_ros sim.launch.py` (one `coord_agent` process per car).
- Hardware in the loop (one JetAuto plus ghost cars on a second computer):
  [`docs/SCENARIO_HIL.md`](docs/SCENARIO_HIL.md), launch files `hil.launch.py` and
  `hil_ghosts.launch.py`, and the robot-side tools in [`jetauto_toolkit/`](jetauto_toolkit/).
- Measured actuation delay, braking and Wi-Fi latency: [`docs/HW_MEASUREMENTS.md`](docs/HW_MEASUREMENTS.md).

## Viewing the robot models

```bash
./tools/build_urdf.sh --serve
```

This flattens the `.xacro` packages in `Robot_Description files/` into plain URDF (installing
`xacro` if needed) and serves a three.js viewer with joint sliders; no ROS install is required.
`viewer/` is generated and gitignored. Serve it over http, because browsers block ES modules on
`file://` URLs.

## Documentation

| Document | What it covers |
|---|---|
| [`ARCHITECTURE_README.md`](ARCHITECTURE_README.md) | Guided tour of the code for new readers |
| [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) | Full design: layers, assumptions, guarantees |
| [`docs/INTERFACES.md`](docs/INTERFACES.md) | Message formats and the `cbf_filter` contract |
| [`docs/RESULTS_STAGE2.md`](docs/RESULTS_STAGE2.md) | Stage 2 sweep results on the measured robot parameters (the report has the final numbers) |
| [`TEAM_HANDOFF.md`](TEAM_HANDOFF.md) | JetAuto ROS channels and the integration starting point |
| [`docs/SCENARIO_SIM.md`](docs/SCENARIO_SIM.md), [`docs/SCENARIO_HIL.md`](docs/SCENARIO_HIL.md) | Plans for the simulation and hardware-in-the-loop scenarios |
