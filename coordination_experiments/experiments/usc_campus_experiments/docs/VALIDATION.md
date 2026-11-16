> Historical integration report: earlier hand-placed layouts are superseded.
> Current map-derived locations and rules are in [REAL_MAP_LOCATIONS.md](../../../docs/REAL_MAP_LOCATIONS.md).

# Validation — November 15, 2026

This section records the original campus integration. On November 16 the
braking, merge and corridor scenarios were added; the current campus
suite has **11 passing tests**. Legacy fails the new braking clearance gate and
lane_qp passes. See the parent project's
[campus braking report](../../../docs/CAMPUS_BRAKING.md) and
[five-scenario report](../../../docs/CAMPUS_SCENARIOS.md) for the new evidence.

## Recorded campus runs

All runs use seed 3, unchanged controller/margin parameters, the new campus map
with trees, and Shaili's visual assets on the planar plant. Body clearance
requirement is 0.30 m. Values below are margins above that requirement.

| Scene | Backend | Delay | Overlay | Result | Minimum clearance margin |
|---|---|---|---|---|---|
| Intersection | legacy | 0 ms | off | PASS; all three finish | +0.400 m |
| Delayed requests | legacy | 150 ms | on | PASS; all three finish | +0.400 m |
| Intersection | lane_qp | 0 ms | off | PASS; all three finish | +0.400 m |
| Delayed requests | lane_qp | 150 ms | off | FAIL; stalls | +0.558 m |

No physical contacts, disc-clearance violations or shared-region overlaps were
recorded in these four runs. All cars discovered both peers before requesting.
The delayed case's requests span 100 ms, within the configured 150 ms window.
Detailed numerical evidence is in [validation_results.json](validation_results.json).

The passing legacy runs include 24 infeasible-filter ticks each; the passing
candidate intersection includes 28. These counts are retained in the summaries;
passing the physical experiment gates does not establish feasibility at every
control step. The stalled candidate delay run has 6,382 infeasible ticks.

These campus routes use a different lane separation and shared-region size
from the synthetic scenes. Campus intersection success does not demonstrate a
fix for the existing synthetic intersection stalls. No controller equations,
acceleration bounds, uncertainty margins or scheduler logic were changed here.
These are single-configuration integration results, not a hardware claim.

## Automated checks

Seven integration tests pass:

- Composed campus static geometry matches the supplier's compiled map.
- The eight overlay geoms are noncolliding, and enabling them preserves the
  deterministic one-second plant trajectory and controller log exactly.
- Both campus cases have routes free of sampled static contacts, with starts
  outside the request horizon.
- Dropping all messages leaves every controller's peer table empty.
- Delayed requests actually exercise contention after peer discovery; a short
  run remains an explicit failed completion result.
- PLY/LAZ counts are checked and PLY cropping preserves properties and bounds.
- Runtime imports and generated asset paths stay inside the standalone folder;
  all three cars have the local Shaili mesh visuals.

Route preflight samples 202 points per route at no more than 0.10 m spacing.
It checks the physical bounding cylinder against static-map contacts and does
not establish continuous obstacle clearance. Full runs evaluate contacts and
pairwise disc clearance at each 5 ms physics step.

Headless EGL renders were generated and inspected. Interactive GUI controls
have not been exercised in this workspace. PLY payload data were read; LAZ was
preserved and its header inspected, without independently decoding all returns.

The complete source/asset archive was extracted under `/tmp`. From outside the
repository, the extracted copy successfully inspected/cropped its cloud and ran
a short three-car simulation with the overlay. The short run correctly exited
1 because it had not completed its objectives. Generated asset paths referenced
only the extracted folder, and all 378 recorded source hashes matched. See
[portability_results.json](portability_results.json). The installed interpreter
supplied dependencies; the extracted source did not import the parent project.

## Reproduce

From the experiment folder:

```bash
.venv/bin/python -m unittest discover -s tests -v
.venv/bin/python run.py --scene intersection --backend legacy --render
.venv/bin/python run.py --scene delay_window --backend legacy --pointcloud --render
.venv/bin/python run.py --scene intersection --backend lane_qp
.venv/bin/python run.py --scene delay_window --backend lane_qp
```

The last command exits 1 and saves its failed result. Keep those failures in
comparisons. The two scene YAMLs, local controller config, runtime snapshot and
source checksums are included so subsequent changes can be compared explicitly.

## Remaining work

1. Fix and broadly validate the CBF/uncertainty model separately, retaining the
   known synthetic regressions and measured bounds.
2. Resolve the scheduler's grant-expiry stopping-envelope and startup issues.
3. Broaden campus seed/delay/loss comparisons now that all five cases exist;
   the original four synthetic scenes remain independent evidence.
4. Calibrate plant dynamics and validate localization-derived pose/velocity.
5. Add and validate all-simulation ROS transport before the mixed real/sim
   adapter, frame/clock calibration and physical runs.

The environment and point-cloud integration in this milestone are complete;
those controller and hardware tasks remain separate.
