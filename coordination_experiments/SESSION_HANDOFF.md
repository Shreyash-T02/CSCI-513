# Resume point — November 27, 2026

## Latest work: TurtleBot3 and LIMO in the mixed fleet

The user asked to replace the MentorPi cars in `--fleet mixed` with a TurtleBot3
Waffle Pi (car 1) and an AgileX LIMO Ackermann (car 2) using staged files in
CarCSCI/internal/csci513_robots/ and NOTES.txt. Those files were not available
anywhere, so at the user's direction the upstream ROBOTIS (humble, 90a68bd) and
AgileX limo_ros2 (dcc5a86) descriptions were vendored instead. If NOTES.txt
turns up, check it against assets/robot_turtlebot3, assets/robot_limo and the
radii in config/robots.yaml. Flattened URDFs come from tools/flatten_robot_urdfs.py.
The importer now accepts primitive visuals. MentorPi entries remain in the catalog.
All suites pass. Uniform results are unchanged. The mixed 1:10 delay_window
lane_qp case now deadlocks safely (backup_tubes_overlap). It passes while car 1
+ car 2 radii total ≤ 0.405 m and stalls at 0.41 m. Radii were not shrunk. See
docs/provenance/turtlebot_limo_fleet_validation.json.

## Previous work: publication and mixed-fleet integration

User requested pushing all local work to shreyash-dev. Checkpoint aea1974
contains mapped routes, scoped lane model, GPU selection and completion plan.
Merged remote MentorPi/mixed-fleet commits through 76aa383, preserving all 50
imported robot assets byte for byte. Resolved CLI/runner/preflight/provenance
conflicts with both explicit public-route activation and per-car radii intact.
Uniform remains default; mixed remains opt-in. No safety parameters reduced.

Post-merge: 443 core tests, 30 campus tests and 23 graphics/isolation checks pass.
Both scaled mixed-fleet intersection and delayed requests complete 3/3 with
zero contacts/region overlap and represented-surface checks passing. See
docs/provenance/publication_merge_validation.json. Original team files remain
unchanged. The unrelated top-level mujoco_experiments/ remains untracked.
Hardware integration remains planned, not completed.

## Previous work: agreed deliverable and completion plan

User confirmed the actual deliverable is one physical robot plus two simulated
cars. Teammates already provide ROS, localization and calibration; reuse their
stack and verify compatibility rather than scheduling replacements. Added
docs/PROJECT_COMPLETION_PLAN.md with owners, dependencies, phase budgets,
acceptance gates, experiment matrix and final submission requirements.

Important verified gaps: ROS coord_agent does not yet activate the public-route
model; HIL launch lacks complete campus/contract selection; campus MuJoCo runner
still integrates all three cars. Add an external measured Car 0 / two-ghost
mode and explicit ROS parity before hardware trials. Check the supplied lane
error budget against transfer_eps=0.02 m and real physical route space; avoid
double map scaling, duplicate real actuation delay or GUI-coupled live clocks.
No hardware command, deployment, commit or push was performed while planning.
User authorized publishing all current route/controller/GPU/plan work to
shreyash-dev. Preserve the newer remote MentorPi/mixed-fleet commits during
integration; do not overwrite their geometry or per-car footprint support.

## Previous work: portable automatic viewer GPU selection

User explicitly rejected lighter rendering; no quality, model, physics or CBF
changes were made for this task. New campus/graphics.py probes an invisible
GLFW context in subprocesses before any parent MuJoCo/OpenGL imports. Auto keeps
working native drivers, honors explicit overrides, and on Linux probes NVIDIA
then Mesa offload only after a native failure/software result. Fallback leaves
the original environment/quality available. --graphics auto|system|nvidia and
COORD_GRAPHICS control selection. run.py graphics reports details; campus live
runs save graphics.json. Root synthetic/prototype --viewer receives selection
before subprocess launch; macOS uses the installed sibling mjpython helper.

Actual desktop check: :3 is TigerVNC using llvmpipe by default; both RTX 5080 GPUs
and NVIDIA driver work outside the restricted tool sandbox. Auto selected NVIDIA
and an actual hidden MuJoCo context confirmed RTX 5080, with no manual prefix.
23 graphics/isolation checks pass. Intel/AMD/Apple/Windows policy is mocked-test
coverage, not physical hardware validation. GUI smoke was interrupted; no
automated full interactive completion/performance claim. See docs/GRAPHICS.md.
This GPU work and earlier route/controller work are included in the user-authorized publication.

## Previous work: scoped campus CBF progress model

Traced the stopped-car conflict: at 155 ms age, B*tau=0.5735 m/s and an encounter
row requires negative acceleration at v=0. Original Cartesian rows remain
unchanged. Added an optional public-route stopping-tube model in both isolated
core snapshots; only scaled intersection/delay configs explicitly activate it.
It uses public static geometry, own pose and received reports, with non-reversal,
fixed tracking allowance and homogeneous cooperative-braking assumptions.
Numeric safety/uncertainty bounds and map geometry are unchanged.

Scaled lane_qp intersection and delayed-request cases now complete 3/3 for
seeds 1 and 3, plus a 5% loss delayed run. Minimum baseline body gaps are
0.401667 and 0.396992 m. Generic FastSim CBF-01 remains open. An attempted
broad rollout failed the braking objective and was rejected; braking retains
the prior Cartesian controller and still passes at 0.371451 m body gap.
Mapped seed 1 also passes lognormal:0.1,0.3 delay / ge:0.006,0.3 burst loss.
433 core regressions + 10 path-model tests, 28 campus tests and 4 isolation checks
pass. See docs/CBF01_PATH_MODEL.md for exact activation boundaries and limitations.
This scoped controller work and prior mapped-route work are included in the user-authorized publication.

## Previous work: scaled campus intersection routes

Selected real wide junction near Fertitta Hall / Flower Street Structure:
full source node (299.5,-356.6), scaled node (29.95,-35.66); source roads
18/121/124/134/142. config/scaled/map_sites.yaml overrides the scaled intersection
site only; full-map locations and configs remain unchanged. Three through-routes
follow six-metre source arms with 0.4 m right-lane offsets and a shared +/-1.5 m
admission box covering sampled close-approach conflicts. No physical geometry,
vehicle dimensions, safety bounds or controller code changed.

Scaled intersection + delayed-request configurations are now exposed in CLI.
Rebuild/preflight with tools/build_scaled_intersection.py; --install writes
configs only after geometric checks pass. Seed 3 legacy passes both with cloud:
minimum body gaps 0.401667 and 0.396992 m (required 0.300 m). lane_qp is safe in
these runs but fails completion: 1/3 and 0/3 finish by 180 s. CBF-01 remains open.
26 campus tests + 4 isolation tests pass. See docs/SCALED_INTERSECTION.md and
provenance/scaled_intersection_validation.json for evidence and commands.
This mapped-route work is included in the subsequent user-authorized publication.

## Previous work: scheduler commitment and discovery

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
