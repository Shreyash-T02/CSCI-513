November 20 update: the explicit forward-lane model restores completion in the
two scaled campus cases with unchanged numeric bounds. See [scope, results and
remaining limitations](CBF01_PATH_MODEL.md). Earlier tables below preserve the pre-fix baseline.

# Supplied 1:10 campus map

November 19: source-derived intersection and delayed-request routes now use a
wide mapped junction near Fertitta Hall / Flower Street Structure. See
[SCALED_INTERSECTION.md](SCALED_INTERSECTION.md) for location evidence, results and
controller limitations. Full-scale routes retain their original locations.

The November 18 Downloads package is preserved byte for byte under
`experiments/usc_campus_experiments/assets/map_scaled/`. Its checksums are in
`assets/map_scaled_provenance.json` beside that directory. No runtime file refers
to Downloads. The original full-scale map and team project files are unchanged.

Select `--map scaled` for the supplied 1:10 campus. `--map full` is the default
and keeps the existing four demonstrations. The supplied scaled MJCF already
uses radians; the importer preserves them. Buildings, trees, signs and the visual
cloud use the supplier's scaling. Robot visuals, 0.4 m collision diameter, 0.3 m
required body gap, speed/acceleration limits, uncertainty model, scheduler and
command delay retain their existing physical units and values.

## Run from coordination_experiments

```bash
# Whole scaled campus and supplied cloud overlay
.venv/bin/python run.py campus --map scaled --mode pointcloud --overview --viewer

# Inspect an existing campus location
.venv/bin/python run.py campus --map scaled --mode sites --site intersection --pointcloud --viewer

# Run the scaled intersection and its delayed-request experiment
.venv/bin/python run.py campus --map scaled --scene intersection --backend legacy --pointcloud --viewer
.venv/bin/python run.py campus --map scaled --scene delay_window --backend legacy --pointcloud --viewer

# Check the scaled Downey route, then run the three-car braking demonstration
.venv/bin/python run.py campus --map scaled --mode check_routes --scene hard_brake
.venv/bin/python run.py campus --map scaled --scene hard_brake --backend lane_qp --pointcloud --viewer

# Reproduce headlessly (writes start/controls/final frames and trajectory)
.venv/bin/python run.py campus --map scaled --scene hard_brake --backend lane_qp --pointcloud --render

# Original full-scale intersection remains available
.venv/bin/python run.py campus --map full --scene intersection --backend legacy --pointcloud --viewer
```

Scaled outputs go to `experiments/usc_campus_experiments/results/scaled/`;
full-scale output paths are unchanged. F6–F10, Space, car labels, follow cameras
and the controller panel work on the scaled braking demonstration too. All cars
are simulated. Interactive viewer behavior has not been manually tested on a
desktop in this session; headless rendered frames were inspected.

![Scaled campus braking with car labels and actual controller status](figures/scaled_campus_braking.png)

## Route suitability and results

The scaled braking configuration follows a **20 m portion of the actual Downey
Way centerline**, source road 36, with 1.5 m starting intervals. The represented
road is 0.5 m wide after scaling. Positions are selected on the source road;
no roads, obstacles or staging areas were added. Three 201-point route sweeps
(0.1 m spacing) found no static contacts or mapped-surface violations. This
sampling does not prove continuous clearance.

Seed 3, zero network delay/loss, `lane_qp`, cloud enabled: braking **PASS**,
minimum body gap **0.3714506455 m**, required **0.300 m**, zero physical contacts.
The leader was moving at 0.3499743770 m/s at the 8 s brake command; all cars
subsequently stopped for at least 1 s. This validates that run only. The legacy
braking safety failure and other controller investigations remain open.

The original Watt/Downey intersection includes a 2.5 m cycleway, and the original
merge uses 2.5 m footpaths. Those become 0.25 m at 1:10 and cannot fit the unchanged
0.4 m conservative footprint. Scaled intersection/delayed requests therefore
use a separately selected existing wide junction; they do not scale those old
routes blindly. Scaled merge and a single-lane demonstration remain unvalidated.

Next: resolve the CBF completion issue and select suitable existing-map merge
and corridor routes. Keep car dimensions and safety bounds unchanged.

## Raw point clouds

The complete PLY and LAZ stay in their original source frame. The provided
overlay scales its meshes by 0.1. Inspection reports both raw bounds and selected
profile bounds. For scaled crops, enter bounds in scaled simulation metres;
the crop tool selects the corresponding source points and scales x/y/z in the
new PLY, preserving colors, labels and intensity. Source files are unchanged.

```bash
.venv/bin/python run.py campus --map scaled --mode inspect --crop 27 -39 33 -32
```

The overlay is visual only. It does not add LiDAR sensing or point-cloud obstacle
constraints to the controllers. Supplier keyboard-driving tools are retained in
the new assets folder; they are separate from the three-car experiment runner.

Initial November 18 integration: 22 campus tests and 4 isolation checks passed, including supplied
geometry/radians, cloud scaling, unchanged vehicle footprint, and full-map
regressions. Recorded details: [scaled_map_validation.json](provenance/scaled_map_validation.json).
