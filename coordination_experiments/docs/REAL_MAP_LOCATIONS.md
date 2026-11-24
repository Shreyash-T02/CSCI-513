The supplied **1:10 profile has a separate intersection selection** near Fertitta
Hall / Flower Street Structure, using 1.4–1.6 m represented roads. See
[SCALED_INTERSECTION.md](SCALED_INTERSECTION.md). Locations and measurements below
refer to the original full-scale profile unless explicitly stated.

# Existing campus locations for the planned experiments

November 18 presentation update: the same mapped demos now have fitted/follow
cameras, car/goal labels, arrows and a live controller panel. The campus suite
has 16 passing checks. See [DEMONSTRATIONS.md](DEMONSTRATIONS.md); no location,
map scale, collision geometry or control behavior changed for those displays.

The demonstrations must use features already present in the supplied USC map.
No invented road branches, corridor walls or parking fanouts are used. The
previous hand-placed layouts are archived rather than presented as realistic
campus evidence. Supplier map assets and the team's original tracked files
remain unchanged.

![Map locations from supplied centerlines, footprints and LiDAR](figures/map_site_atlas.png)

## Location selection

| Experiment | Existing location | Source evidence | Status |
|---|---|---|---|
| Intersection | Watt Way / Downey Way | Road/path rows 272, 298 and 431; four named stop signs | Active map-derived demo |
| Delayed requests | Same Watt–Downey junction | Same geometry; start distances synchronize requests within the delay window | Active map-derived demo |
| Sudden braking | Straight section of Downey Way | Existing straight service-road segment, row 298 | Active map-derived demo |
| Merge | Footpath junction near Bing Theatre / Annenberg | Shared vertex (-28.8, 61.1) in rows 449 and 454 | Active robot path-merge demo; not an automobile on-ramp |
| Single-lane corridor | Narrow footway near Seaver Science Library / Powell Hall | Footway row 321, connected to cycleway row 320 | Review only; physical single-lane suitability unverified |

Rows refer to `experiments/usc_campus_experiments/assets/map/source/usc_osm.txt`.
The site catalog stores the source hash, centerlines, represented widths and
line numbers. Changing the source extract requires reviewing the catalog.

## Geometry and scale

Map coordinates remain in the supplied local ENU metre frame. No map or robot
rescaling was applied. The configured bounding diameter is 0.40 m. Route points
are clipped from source segments, with within-road offsets for opposite travel
directions. Those offsets are positions on existing road surfaces, not new roads.
The builder checks nominal routes for static contacts and source-surface coverage.

The merge's outgoing paths stay on the same existing footpath. Staggered arrivals
and longitudinally separated goals avoid inventing parking branches. The selected
section ends before a mapped tree further along the path. A shared-region box
is a controller annotation; it does not add physical map geometry.

Source widths describe this model, not independently surveyed campus boundaries.
During simulation an evaluator also checks each robot's bounding disc against
the union of those source centerline/width buffers. Leaving that represented
surface fails the run even without physical contact. This diagnostic does not
feed ground truth to the controllers or change CBF bounds.

## Why the corridor is not claimed as complete

The identified footway is represented as 1.3 m wide. Two 0.4 m robots with a
0.3 m body gap require 1.1 m before edge margins. The width alone therefore does
not establish a mandatory single-file passage. Its boundary is visual map data,
not two verified collidable walls.

A sampled search of mapped campus paths at 1 m spacing found apparent tight
cross-sections, but the full robot-cylinder contact check rejected them as
positions inside existing tree/building geometry. This is not an exhaustive
free-space search and does not prove no suitable location exists. It means
there is currently **no verified fixture-free corridor demo**. The old artificial
corridor is removed from the active scene catalog. Do not add walls or change
scale merely to make this experiment appear to fit.

The user has no particular passage to nominate. A future corridor selection
needs an existing clear pinch in this map, a better-resolved map of a real
passage, or another verifiable campus location. Until then, show the candidate
as a location review, not a successful single-lane experiment.

### Corridor options probed (Nov 19)

`find_natural_bottlenecks.py --spacing 0.25` checks 155,051 samples and finds 92
apparent pinches, of which 2 pass the contact check. Row 562 (-55.4, 80.5) is a
dead-end notch in the Bing Theatre footprint and is rejected. The other two
options were probed with `tools/probe_corridor.py`, which casts left/right
`mj_ray`s (groups 0 and 3, z = 0.05, 0.13 and 0.30 m) along the source centerline:

**Option A: footway row 359 at (370.92, 287.55), near Jefferson Blvd.**
On the right, the west facade of building B161 sits 0.77–0.85 m from the
centerline for the whole s ∈ [-3, 3] m. B161 is an unnamed OSM building, 20.7 m
tall, collision piece `b161_building_c1054`, which matches the footprint OBJ
edge. On the left there is no wall. The pinch comes from one mapped tree trunk,
`tree_2620`, radius 0.23 m, centered 0.39 m left of the line. Clear width is
under 1.10 m only for s ∈ [0, 0.4] m, with a minimum of 0.977 m at s = 0.2.
The represented footway is 2.5 m wide, so a 0.63 m channel remains on the other
side of the trunk, and a 0.4 m robot fits there. This is a point obstacle in the
middle of the footway rather than a single-lane gate. It is about 0.5 m long and
depends on the accuracy of one OSM tree position.

**Option B: footway row 321 at (-332.6, -253.5), near SSL / Powell.**
No collidable geometry lies within 8 m of the line, apart from two trees at
1.6 m and 4 m. The 1.3 m width exists only as the source `model_width_m`, so
only the evaluator's surface check enforces it, and the controllers never see
it. Inside that width, robot centers can sit at most 0.9 m apart laterally.

**Which r(τ) the inter-robot CBF uses.** For known peers (τ ≤ `tau_max`),
`PeerTable.views` calls `r_tau(τ, a, |v|, dead_reckon=True)`, which gives
a τ²/2 with a = 3.7 m/s². Each agent advertises
`max(a_max, a_brake, a_bound)` (`agent.py:119`). The `v_max·τ + a τ²/2` form
(`unknown_peer_margin`) applies only to peers older than `tau_max` in the legacy
backend; lane_qp brakes for those instead. Option B becomes single-file once
the required center gap exceeds 0.9 m:

| Gap model | r(τ) needed | τ needed | Constant one-way delay (fresh to 50 ms stale) |
|---|---:|---:|---:|
| 2r + d_min only | 0.20 m | 0.329 s | 0.324–0.274 s |
| legacy (+0.02 m sampling buffer) | 0.18 m | 0.312 s | 0.307–0.257 s |
| lane_qp (+0.02 buffer, +2×0.02 transfer_eps) | 0.14 m | 0.275 s | 0.270–0.220 s |

The earlier ~0.22 s estimate used the `v_max·τ` term, which does not apply to
known peers. Neither option has two collidable walls. Option B is the cleaner
single-lane story if a represented-surface boundary is acceptable. Option A
is a physical pinch only when routes are restricted to the wall side of the tree.

## Current run evidence

Source-derived routes, seed 3, legacy backend, cloud overlay enabled:

| Case | Result | Minimum body gap | Surface/contact checks |
|---|---|---:|---|
| Intersection | PASS | 2.037 m | On represented surfaces; no contacts |
| Delayed requests, 150 ms | PASS | 1.504 m | On represented surfaces; no contacts |
| Straight braking | FAIL: clearance | 0.245 m | On represented surface; no contacts |
| Path merge | PASS | 1.098 m | On represented surfaces; no contacts |

All three cars finish in the passing cases. Delayed requests span 50 ms within
the 150 ms configured window. The braking leader is actually moving at the
event, and all three stop; its clearance miss is retained. No shared-region
overlap is recorded. These results replace, and must not be combined with,
the archived hand-placed-layout baselines. See
[map_derived_baselines.json](provenance/map_derived_baselines.json).

All 13 campus integration checks pass, including map preservation, route contact
and surface preflight, source lineage, rejection of added fixtures, physical
tree collisions, and failure when a robot leaves the represented surface.
The candidate braking check passes; a new full candidate comparison on these
revised locations remains separate work. Headless renders were inspected;
desktop operation and physical-campus calibration are not established here.

## Inspect the locations

From the extension root:

```bash
.venv/bin/python run.py campus --mode sites --site intersection --pointcloud --viewer
.venv/bin/python run.py campus --mode sites --site merge --pointcloud --viewer
.venv/bin/python run.py campus --mode sites --site corridor_candidate --pointcloud --viewer
.venv/bin/python run.py campus --scene merge --backend legacy --pointcloud --viewer
```

`--mode sites` opens only the existing map at the selected location, without
adding test scenery. Replace `--viewer` with `--render` to save a PNG and the
site's source evidence. The full PLY and LAZ remain included.

Rebuild the source-derived routes or review atlas deliberately:

```bash
.venv/bin/python experiments/usc_campus_experiments/tools/build_map_routes.py
.venv/bin/python experiments/usc_campus_experiments/tools/map_site_report.py
.venv/bin/python experiments/usc_campus_experiments/tools/find_natural_bottlenecks.py
.venv/bin/python experiments/usc_campus_experiments/tools/probe_corridor.py --line 359 --center 370.92 287.55
.venv/bin/python run.py test campus
```
