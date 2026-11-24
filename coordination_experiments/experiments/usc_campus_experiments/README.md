**Viewer GPU selection is automatic.** Use `--mode graphics` to diagnose the
renderer, or `--graphics system|nvidia` to override auto mode. Visual quality is
unchanged. See [graphics setup](../../docs/GRAPHICS.md).

**New map:** `--map scaled` selects the supplied 1:10 campus. See
[run commands and supported routes](../../docs/SCALED_MAP.md). Robot/safety dimensions
are unchanged. Scaled `intersection`, `delay_window` and `hard_brake` now have
source-derived routes; see [intersection evidence/results](../../docs/SCALED_INTERSECTION.md).

# Campus demonstrations on existing map features

Use the supplied USC road/path geometry at its current scale. No invented roads,
ramps, parking branches or corridor walls belong in these demonstrations.
The source map, robot assets and complete PLY/LAZ files are included locally.
All cars are simulated; no hardware publisher exists here.

Start with the parent project's [location report and atlas](../../docs/REAL_MAP_LOCATIONS.md).

## Actual locations

| Planned experiment | Map location |
|---|---|
| Intersection and delayed requests | Watt Way / Downey Way junction |
| Following / sudden braking | Existing straight Downey Way section |
| Robot path merge | Existing footpath junction near Bing Theatre / Annenberg |
| Single-lane corridor | Unverified; inspect the narrow path near SSL / Powell Hall as a candidate only |

The corridor candidate is not an active simulation. The represented 1.3 m path
width does not, by itself, force two 0.4 m robots to move single-file. We do not
add walls or rescale the vehicles to manufacture the result.

## View a real map location

From this subsystem folder, using the parent environment:

```bash
../../.venv/bin/python run.py --mode sites --site intersection --pointcloud --viewer
../../.venv/bin/python run.py --mode sites --site merge --pointcloud --viewer
../../.venv/bin/python run.py --mode sites --site corridor_candidate --pointcloud --viewer
```

These commands show the supplied map centered on the chosen site. Use `--render`
instead of `--viewer` for a headless PNG and source-evidence JSON. Drag to rotate
and scroll to zoom. The full map and raw clouds are retained; overlay geoms are
visual only and do not become collision obstacles.

## Run source-derived routes

Car runs now default to a fitted overhead camera, floating car/goal labels,
direction arrows and a live status panel. Use F6 to change view, F7 to follow
a car, F8 for annotations, F9 for the loaded cloud, F10 for the panel, and Space
to pause. The window holds the final verdict until closed. See
[DEMONSTRATIONS.md](../../docs/DEMONSTRATIONS.md) for camera flags and exported frames.

```bash
../../.venv/bin/python run.py --scene intersection --backend legacy --pointcloud --viewer
../../.venv/bin/python run.py --scene delay_window --backend legacy --pointcloud --viewer
../../.venv/bin/python run.py --scene hard_brake --backend lane_qp --pointcloud --viewer
../../.venv/bin/python run.py --scene merge --backend legacy --pointcloud --viewer
```

Current scene definitions trace road/path segments back to the supplied source
extract. The opposite directions on Downey Way use positions within its mapped
width. The merge follows an actual shared source vertex and the same existing
outgoing path. Distinct longitudinal goals and staggered requests are explicit
experiment timing/placement, not added roads.

In addition to contacts, pairwise clearance and region occupancy, the evaluator
checks that each car remains within the represented road/path surface. Source
widths are model data, not surveyed calibration. A short/incomplete or failed
run exits 1 and still saves its evidence. Legacy braking still misses clearance;
previous passing invented-layout results do not establish success here.

Generated XML, CSV, summaries, replay positions and PNGs are saved under
`results/<backend>/<scene>/`. The previous invented-layout configurations are
quarantined in `archive/hand_placed_layouts_2026_11_16/`, with old runs under
`results/archive/`. They are historical inputs, not approved campus demos.

## Different robots per car

`--fleet mixed` gives each car a different robot description and footprint,
all running the same coordination/CBF algorithm and `params.yaml` limits:

| Car | Robot | Source | Footprint radius |
|---|---|---|---:|
| 0 | JetAcker (Shaili) | `assets/robot_shaili` | 0.20 m (`params.yaml`) |
| 1 | MentorPi Mecanum | `assets/robot_mentorpi`, `urdf/mecanum.xacro` | 0.15 m |
| 2 | MentorPi Ackermann | `assets/robot_mentorpi`, `urdf/ack.xacro` | 0.15 m |

```bash
../../.venv/bin/python run.py --scene merge --backend legacy --fleet mixed --viewer
```

The default `--fleet uniform` keeps three JetAckers and the recorded baselines.
Each car's radius feeds its own agent (and so the radius peers receive in its
state messages), its collision cylinder, and the evaluator's pairwise gaps,
region occupancy and surface checks. The MentorPi radius covers its meshes'
0.1286 m horizontal extent. Only geometry is imported: every car keeps the
same planar holonomic plant, so mecanum versus Ackermann drive is not modelled.
Fleets and robots are listed in `config/robots.yaml`. MentorPi wheel and camera
meshes are shown through reduced copies in `assets/robot_mentorpi_visual`
(`tools/reduce_robot_meshes.py`) because the mecanum rollers exceed MuJoCo's
200,000-face STL limit. Results go under `results/fleet_mixed/`.

Seed 3, Nov 22. Minimum body gap, uniform → mixed; both backends gave the same
numbers except braking:

| Scene | Uniform | Mixed | Result (mixed) |
|---|---:|---:|---|
| Intersection | 2.037 m | 2.137 m | PASS |
| Delayed requests, 150 ms | 1.504 m | 1.554 m | PASS |
| Braking, lane_qp | 0.371 m | 0.373 m | PASS |
| Braking, legacy | 0.245 m | 0.270 m | FAIL: clearance (unchanged verdict) |
| Merge | 1.098 m | 1.150 m | PASS |

![Car 0 JetAcker, car 1 MentorPi Mecanum, car 2 MentorPi Ackermann](../../docs/figures/mixed_fleet.png)

## Clouds and checks

```bash
../../.venv/bin/python run.py --mode inspect --crop -222 -149 -191 -118
../../.venv/bin/python run.py --mode check_routes --scene merge
../../.venv/bin/python -m unittest discover -s tests -v
../../.venv/bin/python tools/map_site_report.py
../../.venv/bin/python tools/find_natural_bottlenecks.py
```

The PLY has 2,600,180 points; the preserved compressed LAZ header reports
9,916,053 points. Inspection reads the PLY and LAZ header; LAZ decompression
requires a suitable external reader. The map overlay is a separate reduced
visual representation. `config/map_sites.yaml` records selected sites and the
source hash; `tools/build_map_routes.py` regenerates active routes from source
segments. There are 16 campus integration checks, including display/physics isolation.

The parent project supplies a unified setup and command interface. This subsystem
also retains its earlier local environment/dependency snapshot. Supplier assets
and attribution remain in `assets/map/README.md`: OpenStreetMap contributors
(ODbL), USC Facilities Planning & Management, and USGS 3DEP LiDAR. Shaili's
JetAcker visuals remain on a provisional planar plant, not calibrated vehicle
or localization dynamics. The source map flattens terrain and approximates
buildings/trees; a map location match is not physical-campus validation.
