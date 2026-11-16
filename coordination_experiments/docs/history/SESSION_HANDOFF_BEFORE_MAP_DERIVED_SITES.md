# Resume point — November 16, 2026

All local experiment work is consolidated into this standalone folder.
The parent team's tracked files are restored to baseline commit `d8c408d`.
Start with README.md for current commands and docs/MIGRATION.md for provenance.

The user approved the completed consolidation and asked to resume here next time.
Keep all future experimental changes inside this folder. Do not change the
parent team's existing files or merge upstream as part of routine experiment work.

Completed validation: 391 original-project tests pass; the extension suites
have 470 passing tests and one known expected failure. All 239 original tracked
files match the baseline. Source/backup integrity and standalone archive
extraction checks pass. Git status contains only this new top-level folder.

On November 16, resumed environment work and added the campus `hard_brake`
scenario using the existing runner event. Seed 3 with the cloud overlay:
lane_qp passes (0.371 m minimum body gap); legacy fails clearance (0.245 m,
required 0.300 m). Both stop all three cars with no contacts. Route preflight
is clean. The expanded campus suite passes all 9 tests. See
docs/CAMPUS_BRAKING.md for evidence and commands.

Also added campus `merge` and `corridor` on November 16. Both backends pass
their seed-3, zero-configured-delay, cloud-overlay baselines. Corridor includes
two orange artificial collidable walls, explicitly labeled as test fixtures.
Minimum body gaps: merge 1.100 m for both, corridor legacy 0.515 m and lane_qp
0.537 m. All 11 campus tests pass. See docs/CAMPUS_SCENARIOS.md.

Next environment milestone: run broader campus seed/delay/loss comparisons
across all five scenarios. Keep the CBF
stall investigation separate and preserve existing failed verdicts. Ultimately
the objective remains one physical Car 0 and two simulated cars, after validated
all-simulation ROS transport, localization and hardware bring-up.

```bash
cd /home/thorats/CSCI-513/coordination_experiments
.venv/bin/python run.py doctor
.venv/bin/python run.py campus --scene intersection --backend legacy --pointcloud --viewer
.venv/bin/python run.py campus --scene hard_brake --backend lane_qp --pointcloud --viewer
.venv/bin/python run.py campus --scene merge --backend legacy --pointcloud --viewer
.venv/bin/python run.py campus --scene corridor --backend lane_qp --pointcloud --viewer
.venv/bin/python run.py synthetic --scene corridor --backend lane_qp --viewer
```

Subsystems:

- `experiments/usc_campus_experiments/`: supplied new map, collidable trees,
  cloud overlay, full PLY/LAZ, and all five three-car scenario definitions.
- `experiments/mujoco_experiments/`: original four synthetic scenarios,
  geometry importer, ROS 1 bag inspector and older two-car prototype.
- `experiments/gtsam_experiments/`: pose graph, bag tools, live lidar/gyro node,
  replay and separate ROS/Jetson setup.
- `vendor/coord_stack/`: preserved experimental CBF/timestamp changes, FastSim,
  scheduler, ROS source, tests and parameters. Edit this copy for future controls
  work; do not edit the parent team's folders.

The campus experiment retains its own frozen dependency snapshot. Launch tools
in separate processes through run.py; do not mix their Python module state.
Original environments, data and results were retained. Backups are under
`.local/backups/`; source provenance is under `docs/provenance/`.

Known scientific issues remain: synthetic experimental-CBF stalls, synthetic
legacy braking clearance miss, campus candidate delayed-request stall,
scheduler grant-expiry stopping envelope, unvalidated controller-ready
localization velocity and uncalibrated plant dynamics. All cars are simulated.
No hardware or ROS execution was validated by the migration.

GitHub `stage2` commits `801e3cf` and `e27ef8a` were observed previously but not
merged. They contain startup-race and HIL/ghost-tooling changes. Treat upstream
adoption as separate work; baseline restoration did not incorporate them.
No consolidation changes were committed or pushed.

Historical context is preserved in docs/history/SESSION_HANDOFF_PRE_CONSOLIDATION.md.
