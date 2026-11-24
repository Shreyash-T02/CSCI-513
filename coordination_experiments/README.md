November 20 update: the explicit forward-lane model restores completion in the
two scaled campus cases with unchanged numeric bounds. See [scope, results and
remaining limitations](docs/CBF01_PATH_MODEL.md). Earlier tables below preserve the pre-fix baseline.

# USC campus coordination experiments

A self-contained workspace for the CSCI-513 connected-car project. All experiment
code, controller snapshots, map assets and dependency pins live here; the team's
original project files are unchanged. **All three cars are currently simulated.**

The supplied **1:10 map is now selectable** with `--map scaled`, including the
point-cloud overlay, a checked three-car braking route, and existing-map
intersection/delayed-request routes. See [scaled intersection results](docs/SCALED_INTERSECTION.md). See [scaled-map run
commands and route limits](docs/SCALED_MAP.md). Original map remains the default.

November 19: integrated scheduler discovery/commitment fixes in both isolated
runtimes; the seed 1 mutex regression now passes. The separate CBF completion
issue remains open. See [grant-fix validation](docs/GRANT_FIX.md).

## Completed

- Integrated the supplied USC campus map, existing buildings/trees, point-cloud
  overlay, and complete PLY/LAZ files.
- Located demonstrations on existing map features: Watt Way–Downey Way for
  intersection/delayed requests, a straight Downey Way section for braking, and
  an existing footpath junction near Bing Theatre/Annenberg for robot merging.
- Connected three MuJoCo cars to the decentralized scheduler, CBF and delayed/lossy
  message channel. Added contact, clearance, region-occupancy and mapped-surface checks.
- Preserved the four original synthetic experiments, GTSAM localization/bag tools,
  CBF investigation tools and ROS source in isolated snapshots.
- Added a unified launcher, reproducible setup, integration tests, source provenance
  and an annotated [map-location atlas](docs/figures/map_site_atlas.png).
- Added fitted/context/follow cameras, labeled cars and routes, and a live
  scheduler/CBF status panel. See the [demo controls and preview](docs/DEMONSTRATIONS.md).

No artificial roads or walls are used in the active campus demos. Earlier invented
layouts are archived. A genuine single-lane corridor remains unverified.

## Viewer graphics

Viewer commands now automatically select a working hardware renderer when
available; manual NVIDIA prefixes are no longer needed. Native AMD/Intel/Apple
drivers are preserved, with a software fallback and unchanged visual quality.
Run `.venv/bin/python run.py graphics` to diagnose a machine. See
[graphics selection and teammate setup](docs/GRAPHICS.md).

## Setup and run

Tested on Linux x86_64 with Python 3.10. From a fresh checkout:

```bash
git clone --branch shreyash-dev https://github.com/Shreyash-T02/CSCI-513.git
cd CSCI-513/coordination_experiments
bash tools/setup.sh
.venv/bin/python run.py doctor
```

Inspect an existing map location, then run the merge demonstration:

```bash
.venv/bin/python run.py campus --mode sites --site merge --pointcloud --viewer
.venv/bin/python run.py campus --scene merge --backend legacy --pointcloud --viewer
```

The car demo now opens with an overhead view and status panel. **F6** changes
views, **F7** follows a car, **F8** toggles annotations, **F9** toggles the loaded
cloud, **F10** toggles the panel, and **Space** pauses/resumes. The final result
stays visible until you close the window (`--close-on-finish` opts out).

Other active scenes: `intersection`, `delay_window`, `hard_brake`. Choose
`--backend legacy` or experimental `--backend lane_qp`. Use `--render` instead
of `--viewer` for headless EGL PNGs and logs. A desktop display is needed for the viewer.

```bash
.venv/bin/python run.py campus --mode inspect
.venv/bin/python run.py test campus
.venv/bin/python run.py test all
```

Use `run.py --help` for all tools and `run.py <command> --help` for their options.
Results are saved in the relevant subsystem's ignored `results/` folder. Virtual
environments and private backups are also excluded from Git. Optional downloaded
ROS 1 sample prefixes remain local; they are not needed for the campus demos.

## Completion roadmap

The deliverable is **one physical Car 0 plus two simulated cars**, reusing the
team's existing ROS, localization and calibration. The [detailed completion
plan](docs/PROJECT_COMPLETION_PLAN.md) covers interfaces, ROS/controller parity,
hybrid integration, remaining mapped cases, hardware sessions and final evidence.

## Current results and next steps

The latest campus suite has **16 passing checks**. Seed-3 map-derived legacy runs
pass intersection, delayed requests and merge. Legacy braking still misses the
0.300 m clearance requirement; controller stalls and the scheduler grant-expiry
issue remain documented. Failed experiments retain their failed verdicts.

Next:

1. Review the new camera/status views on the desktop and finalize demonstration evidence.
2. Run broader seed, network-delay and packet-loss comparisons at those locations.
3. Find and verify a real single-lane passage without adding obstacles or changing scale.
4. Resolve the CBF/scheduler failures, validate localization and dynamics, then
   progress through all-simulated ROS 2 to one real Car 0 plus two simulated cars.

ROS/HIL execution and hardware readiness are not established by these simulation results.

See [map locations and evidence](docs/REAL_MAP_LOCATIONS.md),
[all commands and organization](docs/USAGE.md), [development rules](docs/DEVELOPMENT.md)
and the [session handoff](SESSION_HANDOFF.md).

Map credits: © OpenStreetMap contributors (ODbL), USC Facilities Planning &
Management, and USGS 3DEP LiDAR. Keep the supplied
[map attribution](experiments/usc_campus_experiments/assets/map/README.md) when sharing.
