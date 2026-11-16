# USC campus coordination experiment

Three simulated cars on the supplied USC University Park map, using the actual
decentralized Agent → peer table → lease lock → CBF pipeline. Includes the new
map's buildings, stop signs, collidable tree trunks, visual point-cloud overlay,
and complete PLY/LAZ files. All files needed to run are inside this folder.

This is an all-simulation experiment. Car 0 is the future physical-car slot;
no ROS connection or hardware publisher exists here.

## Setup

Python 3.10 or newer, from this folder:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-lock.txt
```

An environment has already been created in this workspace. On another machine,
recreate it with the commands above. No parent repository or Downloads folder
is needed. A desktop display is needed for `--viewer`; headless PNG rendering
uses EGL on this Linux system.

## Open the map and point cloud

```bash
# Campus map, including trees
.venv/bin/python run.py --mode map --viewer

# Same map with the supplied height-colored point-cloud overlay
.venv/bin/python run.py --mode pointcloud --viewer

# Whole-campus PNG without opening a window
.venv/bin/python run.py --mode pointcloud --overview --render
```

Scroll to zoom; drag to rotate. The default view centers on Watt Way / Downey
Way. `--overview` shows the whole campus. MuJoCo's geom-group 1 control toggles
the point-cloud overlay. Group 3 collision meshes are hidden visually but still
collide; group 4 shows our route markings and robot visuals.

## Run three cars

```bash
.venv/bin/python run.py --scene intersection --backend legacy --pointcloud --viewer
.venv/bin/python run.py --scene delay_window --backend legacy --pointcloud --viewer
.venv/bin/python run.py --scene hard_brake --backend lane_qp --pointcloud --viewer
.venv/bin/python run.py --scene merge --backend legacy --pointcloud --viewer
.venv/bin/python run.py --scene corridor --backend lane_qp --pointcloud --viewer

# Headless run with initial/final PNGs and trajectory logs
.venv/bin/python run.py --scene intersection --backend legacy --pointcloud --render

# Preserve experimental-controller results, including failed completion
.venv/bin/python run.py --scene delay_window --backend lane_qp --pointcloud --render
```

Cars 0, 1 and 2 are blue, amber and green. Each controller sees only its own
measured state and delivered messages. Public routes/regions are map inputs;
ground truth is used separately for evaluation. Commands pass through the
configured actuation-delay queue before MuJoCo velocity actuators receive them.

`--seconds 10` shortens a run. Incomplete runs exit **1**, even if collision-free.
Full runs also exit 1 when any safety, completion, discovery or contention gate
fails. Logs are still written. Network overrides:

```bash
.venv/bin/python run.py --scene intersection --backend legacy \
  --delay lognormal:0.1,0.3 --loss ge:0.006,0.3 --seed 3
```

Each run writes `results/<backend>/<scene>/`: `summary.json`, `trajectory.csv`,
`scene.xml`, `replay_states.npz`, and PNGs with `--render`. Generated scene XML
resolves assets to the current folder location; rerun after moving the folder.

## Work with the full point clouds

```bash
# Read PLY data and LAZ header; report bounds, counts, labels and frame
.venv/bin/python run.py --mode inspect

# Crop the PLY around the test junction, retaining RGB, label and intensity
.venv/bin/python run.py --mode inspect --crop -222 -149 -191 -118
```

The crop is saved as `results/junction_crop.ply`, with an inventory JSON beside
it. The PLY contains **2,600,180 points**; the compressed LAZ header reports
**9,916,053 points**. LAZ is preserved in full; the inspection command does not
decompress it. Open the raw files with CloudCompare/MeshLab or use an appropriate
LAS/LAZ reader. PLY label values differ from LAS classification codes; see the
inventory and the supplier's README.

The rendered overlay is the supplier's separate, reduced mesh representation.
It is visual only. Buildings and tree trunks use their supplied collision
geometry; cloud points do not automatically become obstacles or live sensors.

## Organization

```text
usc_campus_experiments/
  run.py                    single entry point
  requirements*.txt         direct dependencies and tested lock
  config/                   one local controller parameter file + campus scenes
  src/campus/               map composition, plant runner, cloud tools, CLI
  vendor/                   frozen core, channel, path loader and ROS-free bridge
  assets/map/               complete supplied new campus package, unchanged
  assets/robot_shaili/       local copy of Shaili's robot description
  data/pointcloud/           complete PLY and LAZ, copied rather than symlinked
  tests/                    integration checks
  tools/                    source verification and standalone archive export
  docs/                     architecture, provenance, results and remaining work
  results/                  generated outputs (ignored by Git)
```

`vendor/` is a deliberate snapshot so this experiment can move independently.
Changes to the parent repository do not silently change these results. The only
adaptation inside the frozen runtime is its default config-file location; the
controller, margins and scheduler equations are unchanged. See
[ARCHITECTURE.md](docs/ARCHITECTURE.md) before updating that snapshot.

## Verify and share

```bash
.venv/bin/python -m unittest discover -s tests -v
.venv/bin/python run.py --mode check_routes --scene intersection
.venv/bin/python run.py --mode check_routes --scene delay_window
.venv/bin/python run.py --mode check_routes --scene hard_brake
.venv/bin/python run.py --mode check_routes --scene merge
.venv/bin/python run.py --mode check_routes --scene corridor
.venv/bin/python tools/verify_sources.py
.venv/bin/python tools/package.py
```

The archive includes source code, configuration, tests, map assets and both raw
clouds. It excludes the virtual environment and generated outputs. Unpack it,
create the environment, and use the same commands.

## Current limits

The routes are hand-placed experimental lanes around the mapped junction; they
are not surveyed lane centerlines or approved hardware trajectories. The five
campus cases cover intersection, delayed requests, hard braking, merge and
corridor. The earlier synthetic cases remain separate evidence.

`merge` has two cars on the main approach and a third on an experimental side
approach, followed by distinct downstream parking goals. `corridor` has two cars
queued against an oncoming car through a bottleneck. Its two orange walls are
**artificial collidable test fixtures**, not surveyed map obstacles. The model
name, preview captions and summary metadata identify them explicitly.

With seed 3, zero configured delivery delay and the cloud overlay on, both
backends complete merge and corridor with no contacts or shared-region overlap.
This is baseline integration evidence, not a delay/loss robustness claim.
See the parent project's [scenario report](../../docs/CAMPUS_SCENARIOS.md).

In `hard_brake`, three cars follow the same Downey Way lane. At 8 s, moving
Car 0 receives a zero-speed hard-stop command; followers retain their nominal
speed targets. Success requires a moving leader at the event, all three cars
stopped for one second, and the standard clearance/contact gates. There is no
shared-region lock in this case. With seed 3 and no delivery delay, `lane_qp`
passes with a 0.371 m body gap; legacy fails with 0.245 m (required: 0.300 m).
The legacy command intentionally exits 1 and retains that failed result.

The imported visuals are Shaili's **JetAcker** over a planar holonomic test plant,
preserving the previous asset choice. Neither their appearance nor the map
package's separate JetAuto example establishes calibrated hardware dynamics.
Plant gains and inertia remain provisional.

The map flattens terrain, approximates building outlines and tree positions,
and can omit obstacles. The controller has peer/stop-line constraints; it has no
general obstacle planner or point-cloud obstacle barrier. Route checking samples
the car's bounding cylinder against static map geometry and is not a continuous
clearance proof. Campus successes do not fix the original synthetic CBF stalls
or the scheduler's grant-expiry issue. See [VALIDATION.md](docs/VALIDATION.md).

## Attribution

Map footprints, roads and stop signs: © OpenStreetMap contributors, ODbL.
Building codes/names: USC Facilities Planning & Management. LiDAR: USGS 3DEP
`CA_LosAngeles_1_B23` (2023), public domain, as documented by the supplier.
Keep the supplied [map README](assets/map/README.md) and these credits when
sharing. Its provenance claims are preserved, not independently certified here.
