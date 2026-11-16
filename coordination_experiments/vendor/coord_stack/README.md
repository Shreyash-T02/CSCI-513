# CSCI-513

Decentralized coordination of connected cars through shared regions (intersection,
merge, single-lane corridor): a transferable CBF safety filter, a decentralized lease
lock and latency-aware margins. New to the repo? Read
[ARCHITECTURE_README.md](ARCHITECTURE_README.md) first: it explains what is built so
far and how it fits together. The full design docs are in [`docs/`](docs/), starting with
[ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Stage 1: `coord_core` + `fastsim`

`coord_core/` is the ROS-free core every environment runs: the lease-lock protocol
(`lock/`), the peer table with dead reckoning and r(τ), and the `cbf_filter` contract
with a stub filter. `fastsim/` is the headless simulator: seeded delay/loss channel,
path dynamics, scenarios, metrics and sweeps.

Setup (Python ≥ 3.10):

```bash
python -m venv .venv && . .venv/bin/activate     # Windows: .venv\Scripts\activate
pip install -e ".[test]"
```

Tests:

```bash
pytest                                           # unit, property (300 seeds), acceptance
COORD_PROPERTY_SEEDS=2000 pytest tests/test_protocol_property.py   # full property run
pytest -m "not slow"                             # skip the 20-seed acceptance tests
```

One run, all four variants side by side, with a plot in `results/plots/`:

```bash
python -m fastsim.run --scenario intersection_4 --variant all \
    --delay lognormal:0.1,0.3 --loss ge:0.006,0.3 --seed 3 --plot
```

Smoke sweep (480 runs, parallel) with `min_h` and `time_to_clear` plots, then replay any
row bit for bit:

```bash
python -m fastsim.run_sweep --name smoke --plot   # -> results/smoke/
python -m fastsim.replay results/smoke --row 372
```

Spec strings: delay `const:d`, `uniform:a,b`, `lognormal:p50,p95`, `trace:file`;
loss `none`, `bernoulli:p`, `ge:p,r` (Gilbert-Elliott, stationary loss p/(p+r)),
`trace:file`. Variants: `full`, `cbf_only`, `cbf_no_margin`, `fifo_only`.

What the M2 evidence shows (`tests/test_acceptance.py`, 20 seeds per case):

- `cbf_only` deadlocks at the symmetric 4-way intersection; `full` resolves it.
- `full` has no collisions, deadlocks or mutual-exclusion violations with delay
  p95 = 0.6 τ_max and 2 % bursty loss, and stays collision-free past τ_max by
  stopping at the line (graceful degradation).
- `cbf_no_margin` violates the barrier in queues under delay; `full` does not.
  On intersection_4 the lock admits one car at a time, so this shows up only where
  cars follow each other (intersection_N).

The controls handoff is now available as the experimental `lane_qp` CBF backend.
The existing `legacy` backend stays the default because the candidate still fails
delayed-message completion checks; the original exclusion regression remains open. See
[CBF integration](docs/CBF_INTEGRATION.md) for structure, reproducible comparisons,
and the remaining work before ROS/hardware promotion.

## GTSAM experiments

[`gtsam_experiments/`](gtsam_experiments/README.md) is an isolated localization
experiment with its own Python environment: a planar pose-graph demo, offline
robot-bag tools, and a live JetAuto lidar/gyro odometry test using GTSAM iSAM2.
Start with the [hardware guide](gtsam_experiments/HARDWARE.md) to run on ROS 2
Humble. Generated outputs, local builds, and new recordings are gitignored.

## MuJoCo environment experiments

[`mujoco_experiments/`](mujoco_experiments/THREE_CAR.md) runs three simulated cars
through corridor, intersection, sudden-braking and delayed-request scenes using
our CBF, scheduler and message channel. The cars use Shaili's local URDF meshes
as visuals over the planar test dynamics. It includes headless previews and a campus
geometry importer. The real USC map and live Car 0 connection remain future work;
the current layouts are synthetic and controller failures are recorded explicitly.

## Robot descriptions

`Robot_Description files/` holds two ROS 2 description packages:

| Folder | Package | Robot |
|---|---|---|
| `Shaili's_Robot/` | `jetacker_description` | JetAcker (Ackermann steering) |
| `Robot_we_are_going_to_buy/` | `mentorpi_description` | MentorPi (Ackermann + mecanum variants) |

The hardware-in-the-loop robot is Nirmal's **JetAuto (mecanum)**, which has no
description package in this repo yet. `vehicle.drive` in `config/params.yaml` is set to
`mecanum`; set it to `ackermann` for the JetAcker.

## Viewing the robots

The packages are `.xacro`, which needs ROS to resolve `$(find <pkg>)` and the
`MACHINE_TYPE` / `LIDAR_TYPE` environment variables. `tools/build_urdf.sh`
flattens them into plain URDF and serves a browser-based 3D viewer, so **no ROS
installation is required** — only Python 3.

```bash
./tools/build_urdf.sh --serve
```

That installs `xacro` if missing, generates `viewer/`, starts a local server and
opens the viewer. Without `--serve` it just builds the files.

The viewer has a dropdown with three models, sliders for every movable joint,
and toggles for the grid, origin axes and wireframe.

Re-run the script after editing anything under `Robot_Description files/`.

### Notes

- `viewer/` is generated and gitignored (it contains symlinks to the mesh
  folders, which would not survive a clone). Always regenerate it.
- The viewer must be served over http. Opening `viewer/index.html` directly as
  a `file://` URL will not work — browsers block ES modules and `fetch` there.
- It loads three.js from a CDN, so the first load needs an internet connection.
- Append `?diag=1` to the URL to report load and render state into the server
  log for debugging.
