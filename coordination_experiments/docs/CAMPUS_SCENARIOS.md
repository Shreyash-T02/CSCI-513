> Superseded layouts: this report records the earlier hand-placed experiments.
> Those configurations are archived and are not the realistic campus demos.
> Use [REAL_MAP_LOCATIONS.md](REAL_MAP_LOCATIONS.md) for current locations and evidence.

# Five campus scenarios — November 16, 2026

The campus suite now includes intersection, delayed requests, sudden braking,
merge and corridor. All changes remain within this extension. Team-owned
tracked files, both controller implementations and their parameter bounds are
unchanged.

## New layouts

**Merge:** Cars 0 and 2 approach on a shared main lane; Car 1 approaches on an
experimental side lane. All paths cross one shared region and then use a common
downstream lane before separating toward distinct goals. Parked cars remain
physical bodies and are included in all clearance checks. Starts are outside
the request horizon, and peer discovery occurs through the message channel.
The lane layout is hand-placed on mapped Downey Way, not surveyed traffic design.

**Corridor:** Cars 0 and 2 queue in one direction against oncoming Car 1. Their
routes converge through a 1.2 m opening between two physical orange walls.
The walls are **artificial experiment fixtures** on the campus road; this does
not claim the bottleneck exists in the supplied map. The shared region contains
the bottleneck, and the routes separate again outside it. Goals are distinct.

Both scene definitions retain the full campus map, trees, local robot visuals
and optional point-cloud overlay. Fixtures are added to generated scenes only;
supplier assets are not edited. Scene model names, preview captions and
`artificial_fixtures` / `artificial_fixture_count` summary fields identify them.

## Recorded new baselines

Seed 3; zero configured channel delay; no packet loss; point-cloud overlay on:

| Scene | Backend | Result | Minimum body gap | Margin above 0.300 m |
|---|---|---|---:|---:|
| Merge | legacy | PASS | 1.100 m | +0.800 m |
| Merge | lane_qp | PASS | 1.100 m | +0.800 m |
| Corridor | legacy | PASS | 0.515 m | +0.215 m |
| Corridor | lane_qp | PASS | 0.537 m | +0.237 m |

All three cars finish and settle in each run. No physical contacts, disc-clearance
violations or shared-region overlaps are recorded. All requesters discovered
both peers before their first request. These new cases are not the simultaneous
request test; that remains `delay_window`. "Zero configured delay" still includes
control-step message delivery and the clock allowance.

Full numerical evidence is in
[campus_merge_corridor_results.json](provenance/campus_merge_corridor_results.json).
Each run saves its exact MJCF, summary, CSV, replay states and initial/final PNGs
under the campus subsystem's `results/<backend>/<scene>/` directory.

These are four baseline runs, not a completed seed/delay/loss study. They do not
resolve the candidate's delayed-request stall or legacy braking miss.

## Validation

All 11 campus integration tests pass. Added coverage verifies that merge paths
cross the region, start before requesting, and end at adequately separated
goals. A wall-contact test places a car inside a corridor wall, confirms a
physical contact and verifies the safety gate fails. Route preflight includes
all five scenarios and checks the fixtures as well as the supplier geometry.

Preflight samples each route at at most 0.10 m spacing; it is not a continuous
clearance proof. Full simulations evaluate contacts, pairwise bounding-disc
clearance and occupancy every 5 ms. Headless previews were inspected; interactive
desktop operation remains unvalidated here.

## Run

From the extension root:

```bash
.venv/bin/python run.py campus --scene merge --backend legacy --pointcloud --viewer
.venv/bin/python run.py campus --scene corridor --backend lane_qp --pointcloud --viewer
.venv/bin/python run.py campus --mode check_routes --scene merge
.venv/bin/python run.py campus --mode check_routes --scene corridor
.venv/bin/python run.py test campus
```

Use `--render` instead of `--viewer` for headless initial/final PNGs and the normal
logs. Both backends remain selectable. Network overrides retain their existing
syntax. Next: evaluate the complete campus suite across seeds, delay and loss,
retaining failures and keeping hardware claims separate.
