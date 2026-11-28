November 27 fleet update: `--fleet mixed` now runs a TurtleBot3 Waffle Pi
(car 1) and AgileX LIMO Ackermann (car 2) beside the JetAcker. 443 core, 16
synthetic, 30 campus, 17 localization and 23 graphics/isolation checks pass, plus
391 in the original project. Uniform runs are identical to the previous commit.
The mixed 1:10 delayed-requests lane_qp case is now safe but incomplete (deadlock).
See [fleet validation](provenance/turtlebot_limo_fleet_validation.json).

November 24 publication merge: 443 core, 30 campus and 23 graphics/isolation
checks pass after combining the mapped-route/controller/GPU work with the
MentorPi/mixed-fleet changes. Both mixed-fleet scaled cases complete safely in
the recorded runs. See [merge validation](provenance/publication_merge_validation.json).

Current scheduler update: [GRANT_FIX.md](GRANT_FIX.md) records the November 19
fix, zero mutex overlap in the seed 1 replay, passing regression/lock checks,
and the still-open completion issue. The former expected-failure regression is
now a normal passing test. The report below preserves the migration baseline.

# Consolidation validation — November 15, 2026

This report concerns relocation, runtime isolation and preservation of existing
behavior. It does not resolve the scientific limitations documented by the
individual experiments.

## Original project

All 239 originally tracked files were checked against their SHA-256 values at
baseline commit `d8c408d`. They match exactly. The 11 edited tracked files were
restored only after their modified versions and new additions were preserved.
`git diff --exit-code HEAD` is clean. No baseline code was merged from another
branch. See [RESTORATION_RESULT.json](provenance/RESTORATION_RESULT.json).

The restored parent project's full test suite also passes: **391 passed**. Its
existing multiprocessing test emits a Python fork deprecation warning.

## Consolidated regression suites

| Suite | Result |
|---|---|
| Experimental control stack, FastSim, ROS-free bridge | 426 passed, 1 expected failure |
| Synthetic MuJoCo geometry and coordination | 16 passed |
| Campus map/cloud integration | 7 passed |
| GTSAM pose graph and lidar/gyro localization core | 17 passed |
| Launcher and runtime isolation | 4 passed |

The expected failure is the strict scheduler exclusion reproducer using the
reference encounter equation. Preserving it ensures this migration does not
silently remove the recorded failure stimulus.

The isolation suite was repeated after the parent checkout was restored. It
checks that synthetic controllers and robot assets resolve inside the extension,
the campus tool uses its own recorded snapshot, default config is local, and
the unified launcher preserves the existing tools' help/argument interfaces.

## Behavior comparisons

All four synthetic scenes were rerun with both backends. Their CSV trajectories
are identical over every control tick shared with the saved baselines. Seven
complete physical/scheduler summaries match exactly. The saved legacy
intersection baseline was a shortened 24.445 s run; all 1,467 saved control rows
match the prefix of the migrated full run. Its incomplete verdict is therefore
not compared to the full run's successful completion as though the durations
were equal. See [BEHAVIOR_COMPARISON.json](provenance/BEHAVIOR_COMPARISON.json).

| Synthetic scene | Legacy | Experimental lane_qp |
|---|---|---|
| Corridor | PASS | PASS |
| Intersection | PASS | FAIL: stalls |
| Hard braking | FAIL: minimum clearance margin -0.0553 m | PASS |
| Delayed requests | PASS | FAIL: stalls |

Both synthetic batch commands correctly exit 1 because they contain known
failed experiments. These exits are not regression-suite failures.

A full campus legacy intersection run with the cloud overlay passes with
all three cars finished, no physical contacts, no region overlap and a minimum
clearance margin of +0.400 m. Headless EGL rendering succeeds. Raw PLY inspection
and a junction crop succeed: 2,600,180 source points and 3,628 cropped points.
The preserved LAZ header reports 9,916,053 points.

The GTSAM seed-7 demo runs through the unified command and retains its measured
synthetic RMSE change from 0.102983 m to 0.019217 m. Offline bag inspection of the
copied reference recording finds the expected 1,881 IMU and 479 scan messages.

## Limits

Desktop GUI operation, ROS transport, onboard GTSAM compilation, live localization
accuracy and physical-car operation were not validated by this migration.
Their source/configuration and prior workflows are preserved. Tests and copied
assets do not establish that a hardware workflow is ready to execute.

Existing experiment result files remain in their moved subsystem folders;
fresh migration runs are under `results/migration/`. Original versions of
rebased generated XML files remain in `.local/backups/`.

The source export and extraction checks are recorded in
`docs/provenance/PORTABILITY_RESULT.json`. A copied source folder needs its
environment recreated; virtual environments themselves are machine-specific.

The archive was extracted under `/tmp` and launched from outside both source
trees. Seven command checks passed: doctor/import origins, the isolation suite,
short synthetic and campus runs, cloud inspection/cropping, the GTSAM demo and
reference-bag inspection. Short simulations returned the expected failed
completion verdict. Generated model paths stayed inside the extracted folder,
and its source manifest verified successfully. The installed interpreter
supplied third-party packages; parent-project sources were not used.
