> Superseded layouts: this report records the earlier hand-placed experiments.
> Those configurations are archived and are not the realistic campus demos.
> Use [REAL_MAP_LOCATIONS.md](REAL_MAP_LOCATIONS.md) for current locations and evidence.

# Campus sudden braking — November 16, 2026

The campus suite now has a third scenario, `hard_brake`, alongside intersection
and delayed requests. Changes are confined to this extension. No controller,
uncertainty margin, supplier map asset, or team-owned source file was changed.

## Arrangement and event

All three cars follow the existing 20 m Downey Way experimental lane. Initial
arc lengths are 6.0, 4.5 and 3.0 m. Car 0 targets 0.35 m/s; the followers target
0.45 m/s. At 8 s the leader receives the runner's existing exogenous zero-speed
hard-stop command. Followers continue using their own CBF-filtered controllers.
The normal command-delay queue and MuJoCo servo dynamics remain active.

This isolates the following/braking behavior; it defines no shared-region lock
and does not exercise scheduler admission. Controllers still obtain peer state
only through messages. The default channel has zero configured delivery delay;
control-step delivery and the configured clock allowance still apply.

The full mapped street, tree trunks, local robot visuals and optional point-cloud
overlay remain present. The overlay is visual only and does not supply obstacle
constraints. The route uses the previously hand-placed campus lane; it is not a
surveyed hardware trajectory.

## Measured results

Seed 3, point-cloud overlay on, default vehicle/controller parameters:

| Backend | Leader speed at event | Minimum body gap | Margin above 0.300 m | Result |
|---|---:|---:|---:|---|
| legacy | 0.350 m/s | 0.245 m | -0.0555 m | FAIL: clearance |
| lane_qp | 0.350 m/s | 0.371 m | +0.0714 m | PASS |

Both runs stop all three cars for at least one second. Neither records physical
contacts or region overlap. This reproduces the earlier synthetic braking
pattern on the campus lane; it does not fix the legacy miss or the candidate's
delayed-request stalls. Numerical evidence is in
[campus_braking_results.json](provenance/campus_braking_results.json).

## Checks

Route preflight samples 202 positions per car and finds no static-map contacts
with the bounding cylinder. The checker now treats request-horizon validation
as not applicable when a route has no shared region, instead of indexing a
nonexistent region. This is a sampled contact check, not a continuous-clearance
proof.

Regression coverage checks that the leader was moving at the actual event,
only Car 0 receives the exogenous override, the candidate retains clearance,
all peers are discovered through messages, and a run ending before 8 s cannot
pass the braking objective. Existing campus tests remain in the suite.

```bash
cd /home/thorats/CSCI-513/coordination_experiments
.venv/bin/python run.py campus --scene hard_brake --backend lane_qp --pointcloud --viewer
.venv/bin/python run.py campus --scene hard_brake --backend legacy --pointcloud --render
.venv/bin/python run.py campus --mode check_routes --scene hard_brake
.venv/bin/python run.py test campus
```

The legacy run exits 1 for its recorded clearance failure. Generated results
are under the campus subsystem's `results/<backend>/hard_brake/` folder.

## Next campus work

Merge and corridor were subsequently added on November 16; see
[CAMPUS_SCENARIOS.md](CAMPUS_SCENARIOS.md). The corridor fixtures are explicitly
labeled as artificial. Next, broaden seed/delay/loss comparisons across the five
cases. Keep the unresolved CBF and scheduler investigations separate.
