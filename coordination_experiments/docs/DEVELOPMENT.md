# Development and ownership

## Where to make changes

Use `src/coordination_lab/` for orchestration and shared tooling, and the relevant
folder under `experiments/` for simulation/localization features. Add scenario
definitions next to their runner. Keep input assets and source attribution with
the subsystem that owns them. The root README is the primary command reference.

The CBF/timestamp integration is preserved as an explicit experimental fork in
`vendor/coord_stack/`. It includes the full FastSim and ROS source needed by
those features. Make experimental core changes there, leaving the team's outer
`coord_core`, config, ROS workspace and tests unchanged. Document interface
changes in the local snapshot's `docs/INTERFACES.md` and add relevant regression
coverage in its local `tests/` folder.

The campus snapshot remains frozen separately for reproducing recorded campus
results. If a core change should affect campus too, review/apply it explicitly
and rerun its tests and scenario comparisons. Do not make snapshots share Python
module state; the unified launcher intentionally starts separate processes.

## Parameters and outputs

Each recorded runtime owns its config: `vendor/coord_stack/config/params.yaml`
for the synthetic/FastSim stack, and the campus experiment's `config/params.yaml`
for its snapshot. This is deliberate versioning of two experiments. Within
each runtime, avoid scattering control constants through source files.

Keep generated results in a directory named `results/`. Existing per-tool
defaults are retained to avoid changing experiments. Use absolute `--out` paths
when grouping reports centrally. Virtual environments, build output and local
recovery backups remain untracked. Input maps/clouds and pinned reference
recordings are part of the self-contained source export.

## Validation before a change is shared

Run the relevant subsystem suite, then broader checks if interfaces changed:

```bash
.venv/bin/python run.py test synthetic
.venv/bin/python run.py test campus
.venv/bin/python run.py test localization
.venv/bin/python run.py test core
.venv/bin/python run.py test isolation
```

Preserve known failed experiment verdicts. The former CBF-02 expected-failure
scheduler reproducer is now a normal passing test after the November 19 lock
fix; retain its original reference-controller stimulus. A test suite passing is
not evidence that the separate CBF-01 stall/braking issue disappeared. Store the scenario, config, seed, network
profile and measured physical outcomes with each comparison.

## Updating dependencies or upstream

1. Record the target upstream commit and review its diff against the recorded
   baseline. New GitHub `stage2` work is not automatically present in this fork.
2. Apply selected changes inside this extension and reconcile the experimental
   patch explicitly. Do not change the parent project during this operation.
3. Rerun affected suites and behavior comparisons, including known failures.
4. Update dependency pins, provenance records and the source manifest together.

The source manifest is a deliberate record, not a lock that prevents editing.
Refresh it with `tools/update_manifest.py` after reviewed changes. The integrity
tool reports drift rather than silently accepting a changed snapshot.

## Packaging

`tools/package.py` produces a source archive containing the launcher, experiments,
runtime snapshots, input data and assets. It prunes environments and generated
output. Recreate the environment using the lock file after moving/extracting it.
The editable console command `coord-lab` is a convenience for a source checkout;
`python run.py` is the portable entry point in an extracted archive.

Hardware tooling and ROS sources are preserved. Desktop tests do not validate
ROS transport, sensor calibration, clock/frame alignment or motor commands.
Continue using the dedicated Humble/Jetson setup and documented bring-up work.

## Campus site policy

Use only existing source-map features for campus demonstrations. Do not add
artificial walls, ramps or parking branches to make a planned test fit. Keep
map/vehicle scale unchanged unless the user explicitly requests otherwise.
Record source line/hash evidence and verify surface/contact checks. The corridor
is currently unverified and review-only. See REAL_MAP_LOCATIONS.md.
