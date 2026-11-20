# Resume point — November 19, 2026

## Latest work: scheduler commitment and discovery

Applied selected stage2 discovery change (801e3cf) and fix/granted-commit-point
(774c700) to both isolated core runtimes, preserving own-state timestamps.
Extended stopping reach for positive commands in flight, including increased
braking speed; params and safety bounds unchanged. Parent team files unchanged.
Former reference-encounter xfail is a normal passing regression. Seed 1 mutex
overlap is now 0 (was 100.35 s); still deadlocks with zero cars finished, CBF-01
remains open. See docs/GRANT_FIX.md for assumptions, commands and validation.
Controller suite 431 passed plus targeted protocol 16, campus 23, synthetic 16,
isolation 4; all three documented larger lock bounds pass. Full campus legacy
intersection/delay/merge and scaled candidate braking remain PASS.
User authorized committing and publishing these scheduler changes to
origin/shreyash-dev, together with the preceding scaled-map/presentation commit.
Publication also preserves remote commit 7691560 (corridor ray probes and
margin notes), merged without rewriting its history.

## Previous work: scaled-map integration

User supplied a 1:10 map and explicitly authorized integrating that scale.
Copied complete package unchanged to campus assets/map_scaled, with provenance.
`--map scaled` supports map/cloud/site inspection and a source-centerline
20 m Downey hard_brake route. Full remains default. Vehicle footprint, speeds,
uncertainty and safety parameters remain unchanged. Do not blindly scale full
intersection/merge routes: 0.25 m paths cannot fit 0.4 m bounding cylinders.
Those scaled experiments are explicitly unavailable until existing wider roads
are selected and validated. See docs/SCALED_MAP.md for commands/results/next steps.
Raw cloud files remain full-frame; scaled crops transform XYZ explicitly.
Verified 22 campus tests + 4 isolation checks, source assets unchanged, and full
scaled candidate braking PASS (0.3714506455 m body gap, no contacts).
Scaled-map/presentation changes were committed as 3e48343; the user has now
authorized publishing this commit together with the scheduler update.

## Previous work: demonstration presentation

Added fitted overhead/context/follow cameras, display-only car/goal/region labels,
route arrows, a live scheduler/CBF/speed panel and final-result hold. F6 changes
camera, F7 follows cars, F8 annotations, F9 cloud, F10 panel, Space pause. Generated
demo visuals isolate decorative crowns in group 5 (hidden by default) and make
the visual cloud translucent; physical geometry, map scale and controllers are
unchanged. Use --solid-scenery to show crowns, --close-on-finish to auto-close.

All 16 campus tests pass; three presentation tests include bit-identical moving
trajectories/control logs. Full legacy merge matches all 3,714 prior control-log
rows and physical metrics exactly. Candidate braking still passes. Headless EGL
frames were inspected; live viewer interaction was adapter-tested, not manually
exercised on a desktop. See docs/DEMONSTRATIONS.md and its preview PNG.

The last published commit before this local update is 3c5aa1d.
Do not automatically push new work. An unrelated untracked top-level
mujoco_experiments/ was already present before this task; leave it alone.

## User requirement: use existing campus features

The user rejected invented campus scenarios, artificial corridor walls and the
fabricated merge approach. They want the planned experiments demonstrated at
locations found in the existing university map. They have no particular narrow
passage in mind. Do not invent geometry, alter obstacles or change scale to force
an experiment to fit. Keep all work in this standalone extension; the team's
239 tracked files remain at baseline d8c408d, unchanged. Do not merge upstream
as part of routine experiment work.

## Current locations and active demos

Start with docs/REAL_MAP_LOCATIONS.md and docs/figures/map_site_atlas.png.

- Intersection / delayed requests: existing Watt Way–Downey Way junction.
- Braking: existing straight Downey Way road segment.
- Merge: existing acute-angle pedestrian-path junction near Bing Theatre /
  Annenberg. This is a robot path merge, not an invented automobile on-ramp.
- Corridor: NOT verified. Source row 321 has a 1.3 m footway near SSL / Powell
  Hall, but that does not establish mandatory single-file passage for 0.4 m
  robots. It is review-only, not an active `corridor` scene.

Active route configurations are derived from source segments via
experiments/usc_campus_experiments/tools/build_map_routes.py. The source site
catalog pins the extract hash. Existing supplier geometry remains unchanged;
artificial fixtures are rejected. Evaluators now fail a run that leaves the
represented source road/path surfaces. No controller sees that ground truth.

Seed-3 legacy runs on these revised routes: intersection, delayed requests and
merge PASS. Legacy braking FAILS clearance (0.245 m versus required 0.300 m).
All remain within represented surfaces; no contacts. The current 16 campus checks pass,
including candidate braking. Full candidate comparisons on the revised sites
remain to be run; do not reuse old invented-layout baselines.

A 1 m sampled centerline search found apparent narrow cross-sections but their
robot-cylinder probes collided with existing geometry. No fixture-free corridor
was verified. The search is not exhaustive. Use a real existing passage or a
better-resolved map if a suitable site cannot be established; do not add walls.

Earlier layouts are quarantined under the campus subsystem's
archive/hand_placed_layouts_2026_11_16/. Prior outputs were moved under its
results/archive/ directory. Old reports CAMPUS_SCENARIOS.md / CAMPUS_BRAKING.md
are marked superseded. They are historical evidence, not current demo claims.

```bash
cd /home/thorats/CSCI-513/coordination_experiments
.venv/bin/python run.py campus --mode sites --site merge --pointcloud --viewer
.venv/bin/python run.py campus --mode sites --site corridor_candidate --pointcloud --viewer
.venv/bin/python run.py campus --scene merge --backend legacy --pointcloud --viewer
.venv/bin/python run.py test campus
```

## Project organization and ongoing limits

- experiments/usc_campus_experiments/: original map, clouds, map-derived demos.
- experiments/mujoco_experiments/: earlier four synthetic control experiments.
- experiments/gtsam_experiments/: GTSAM, bag tools, live/replay ROS workflows.
- vendor/coord_stack/: preserved experimental CBF/ROS/FastSim fork. Edit this
  copy, not the parent team's core. Campus retains its own pinned snapshot;
  launch subsystems as separate processes through run.py.

The consolidation previously passed 391 original-project tests and 470 extension
checks with one expected failure. Current campus checks are 13; those historical
counts are not a claim that every suite was repeated after each environment edit.
Original source backups/provenance are under .local/backups/ and docs/provenance/.
The user authorized committing and pushing this extension to `shreyash-dev`
on November 16, with a brief completed/run/next README. Check Git history and
tracking status for the published commit; do not assume publication is still pending.
The eventual goal is one real Car 0 and two
simulated cars; ROS/HIL, live velocity/localization, plant calibration, scheduler
grant-expiry and the CBF stalls remain open. No hardware connection exists.
GitHub stage2 commits 801e3cf / e27ef8a were observed but not merged.
