For the newly supplied 1:10 campus use `--map scaled`; see
[SCALED_MAP.md](SCALED_MAP.md) for supported runs, cloud coordinates and next steps.
The original `--map full` remains the default.

# Detailed usage reference

The car demos now include fitted/context/follow camera presets, annotations and
a live controller/evaluator panel. See [DEMONSTRATIONS.md](DEMONSTRATIONS.md) for
keys and export options. These displays do not change control/physics behavior.

Commands below run from the `coordination_experiments/` source folder.

# Coordination experiments

A standalone research workspace for the CSCI-513 coordination project: the
experimental CBF, delayed-message FastSim comparisons, four synthetic MuJoCo
scenes, the USC campus map and point clouds, and GTSAM localization workflows.
The team's original folders are not dependencies of this workspace.

## Quick start

The local `.venv` is the unified Linux desktop environment. From this folder:

```bash
.venv/bin/python run.py doctor
.venv/bin/python run.py campus --scene intersection --backend legacy --pointcloud --viewer
.venv/bin/python run.py synthetic --scene corridor --backend lane_qp --viewer
.venv/bin/python run.py localization --demo --seed 7 --out results/demo
```

On a new Linux x86_64 checkout, use Python 3.10 (or 3.11 with compatible wheels):

```bash
bash tools/setup.sh
```

The GTSAM 4.2 wheel requires NumPy 1.26.4 in the tested environment; this workspace
pins it. Live ROS/Humble and Jetson builds use the separate hardware setup in
`experiments/gtsam_experiments/HARDWARE.md`. The desktop setup does not install ROS.

## Commands

All arguments following the command name are forwarded unchanged to that tool.
Use `--help` after a command for its own options. Paths passed as arguments are
resolved in the tool's working directory shown below; use absolute paths when
referencing external input files.

| Command | Capability | Working directory / default outputs |
|---|---|---|
| `campus` | Existing-map locations; intersection, delayed requests, braking and path merge | `experiments/usc_campus_experiments/` |
| `synthetic` | Corridor, intersection, braking, delayed requests | `experiments/mujoco_experiments/` |
| `prototype` | Earlier two-car scripted geometry demo | `experiments/mujoco_experiments/` |
| `import-scene` | Registered PLY/PCD/NPZ/mesh importer | `experiments/mujoco_experiments/` |
| `inspect-recording` | Bounded ROS 1 bag inspection | `experiments/mujoco_experiments/` |
| `localization` | GTSAM graph demo / supplied relative-pose constraints | `experiments/gtsam_experiments/` |
| `bag` | ROS bag topic inspection and sensor export | `experiments/gtsam_experiments/` |
| `localization-replay` | Offline lidar/gyro odometry replay | `experiments/gtsam_experiments/` |
| `localization-live` | ROS 2 localization node | `experiments/gtsam_experiments/` |
| `localization-smoke` | ROS 2 localization smoke test | `experiments/gtsam_experiments/` |
| `fastsim` / `sweep` / `replay` | Simulator, parameter sweeps and deterministic replay | `vendor/coord_stack/` |
| `cbf-validate` / `cbf-trace` | Controller comparison and blocking-row investigation | `vendor/coord_stack/` |
| `lockcheck` / `hardware-report` | Scheduler checks / offline hardware identification | `vendor/coord_stack/` |
| `doctor` | Dependency and runtime-import diagnostics | No hardware connection |
| `test` | Separate core, simulation, localization and isolation suites | See below |

Examples:

```bash
.venv/bin/python run.py campus --mode pointcloud --overview --render
.venv/bin/python run.py campus --mode inspect --crop -222 -149 -191 -118
.venv/bin/python run.py campus --scene delay_window --backend legacy --pointcloud --render
.venv/bin/python run.py campus --scene hard_brake --backend lane_qp --pointcloud --viewer
.venv/bin/python run.py campus --scene merge --backend legacy --pointcloud --viewer
.venv/bin/python run.py campus --mode sites --site corridor_candidate --pointcloud --viewer
.venv/bin/python run.py synthetic --scene all --backend lane_qp --render
.venv/bin/python run.py fastsim --scenario intersection_4 --variant all --seed 3 --plot
.venv/bin/python run.py cbf-trace --scenario intersection_4 --seed 3
```

The existing tools and their direct command-line options remain available under
`experiments/` and `vendor/coord_stack/`. Existing result locations and logs were
preserved. The earlier per-experiment environments were also retained; the unified
environment is preferred for new desktop work.

## Organization and ownership

```text
coordination_experiments/
  README.md, run.py, pyproject.toml, requirements-lock.txt
  src/coordination_lab/          unified command interface and runtime selection
  experiments/
    gtsam_experiments/           localization, bag tools, ROS hardware workflow
    mujoco_experiments/          four synthetic scenes, importer and prototype
    usc_campus_experiments/      campus scenes, full map, PLY/LAZ and local assets
  vendor/coord_stack/            frozen experimental control-stack snapshot
  data/reference_recordings/     copied hardware recordings and setup references
  docs/                         migration, architecture, provenance and validation
  tests/                        launcher/runtime isolation checks
  tools/                        setup, source export and integrity checks
  .local/backups/                pre-migration recovery archive and patch (ignored)
```

The runtime snapshot starts from upstream commit `d8c408d` and includes our
uncommitted CBF/timestamp integration as it existed before consolidation. Its
patch against that baseline is included in `docs/provenance/`. It is an explicit
experimental fork; changes there belong to this extension, not the team's core.

The campus experiment retains its earlier independent snapshot and source
manifest for reproducibility. Tests execute each subsystem in a separate process
so those snapshots cannot overwrite each other's Python imports. The synthetic
scenes use the main local snapshot and the campus copy of Shaili's robot assets.

The original project was restored to this checkout's recorded commit, not updated
to another GitHub branch. Newer `stage2` changes remain a separate integration
decision. See [MIGRATION.md](../docs/MIGRATION.md) for the exact file mapping and
recovery instructions, and [DEVELOPMENT.md](../docs/DEVELOPMENT.md) for future changes.

## Validation and sharing

```bash
.venv/bin/python run.py test all
.venv/bin/python run.py test core --quick
.venv/bin/python tools/verify_integrity.py
.venv/bin/python tools/package.py
```

The package command exports the complete source, assets and input data; it excludes
environments, build caches, generated results and private recovery backups.
Recreate the environment after extraction. The folder can run outside CSCI-513.

## Current scientific status

All cars remain simulated. The map-derived legacy baselines pass intersection, delayed requests and path
merge. Legacy braking still fails clearance; earlier synthetic and archived
hand-placed experiments retain their recorded controller stalls.
The synthetic legacy hard-braking clearance failure and experimental intersection
stalls are preserved. The scheduler's grant-expiry issue remains open in the
recorded snapshot. Neither consolidation nor campus successes fix these issues.

The active campus demos now use existing source-map roads and paths, with no
added walls, ramps or parking branches. Intersection/delayed requests use Watt
Way–Downey Way; braking uses a straight Downey Way segment; merging uses an
existing footpath junction near Bing Theatre and Annenberg. A physical single-lane
corridor has not been verified at the current robot scale and is not exposed as
an active demo. Earlier invented layouts and results are archived. Start with
[REAL_MAP_LOCATIONS.md](../docs/REAL_MAP_LOCATIONS.md) and the annotated atlas.

```bash
.venv/bin/python run.py campus --mode sites --site merge --pointcloud --viewer
.venv/bin/python run.py campus --mode sites --site corridor_candidate --pointcloud --viewer
```

GTSAM workflows retain their documented limitations, including no validated
controller-ready velocity source. The map is flattened and incomplete, routes
are experimental, and plant dynamics remain provisional. ROS/HIL execution has
not been validated by this consolidation. See the subsystem guides and
[VALIDATION.md](../docs/VALIDATION.md).

Map attribution: © OpenStreetMap contributors (ODbL); USC Facilities Planning &
Management building information; USGS 3DEP LiDAR as recorded by the supplier.
Keep the campus asset README and source credits when sharing.
