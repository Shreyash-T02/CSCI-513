# Consolidation and recovery

This extension consolidates the local work on November 15, 2026. The original
checkout baseline is commit `d8c408d` on local branch `shreyash-dev`. Restoration
means that exact baseline; it does not mean overwriting the checkout with
GitHub's newer `stage2` branch or its older `main` branch.

## What moved

| Previous location relative to CSCI-513 | New location relative to this folder |
|---|---|
| `gtsam_experiments/` | `experiments/gtsam_experiments/` |
| `mujoco_experiments/` | `experiments/mujoco_experiments/` |
| `usc_campus_experiments/` | `experiments/usc_campus_experiments/` |
| Modified `coord_core/*.py`, config and ROS bridge/node/launch files | `vendor/coord_stack/`, with the original relative paths |
| Added `coord_core/cbf/` | `vendor/coord_stack/coord_core/cbf/` |
| Added `fastsim/investigate_cbf.py`, `validate_cbf.py` | `vendor/coord_stack/fastsim/` |
| Added CBF tests and modified ROS bridge tests | `vendor/coord_stack/tests/` |
| Added CBF docs and modified interface documentation | `vendor/coord_stack/docs/` |
| Modified root README | Preserved in `vendor/coord_stack/README.md`; current instructions are the new root README |
| `SESSION_HANDOFF.md` | Original in `docs/history/`; current handoff at this folder's root |
| Hardware recording references | Copied into `data/reference_recordings/`; originals remain untouched |

All experiment environments, results and input data were moved with their
folders. Existing virtual-environment activation scripts/entrypoints were
updated for their new locations. The unified `.venv` is newly installed and
preferred; old environments remain available for reproducing earlier runs.

The synthetic scene loader now resolves the local control-stack snapshot. Its
URDF importer resolves Shaili's local asset copy in the campus folder. These
are dependency-path changes; controller equations and plant dynamics were not
changed. Direct subsystem scripts retain their original options.

Operational guide paths were updated. Saved model XML files containing old
absolute paths were rebased to the moved assets, preserving their original
versions under `.local/backups/generated_xml_before_rebase/`. Numerical logs,
replay arrays and verdicts were preserved.

## Restoration boundary

Eleven originally tracked files had local edits. Their modified versions were
copied into the isolated runtime before their original locations were restored.
The 11 paths and every original tracked-file checksum are recorded in
`docs/provenance/UPSTREAM_BASELINE.json` and the original-source manifest.
The experimental additions under the old core/test/doc locations were moved
into the local recovery area after their runtime copies were validated.

No commits, merges, resets of the index, or pushes are part of this migration.
The intended final Git status has no modified/deleted tracked files and one
new top-level folder: `coordination_experiments/`.

## Provenance and backup

- `docs/provenance/upstream_source.tar.gz`: byte-exact baseline source for the
  selected dependency packages, config, tests and build definition.
- `docs/provenance/experimental_changes.patch`: the 11-file working-tree patch
  against the original commit, captured before migration.
- `docs/provenance/PRE_MIGRATION_SOURCES.json`: hashes of all 465 original
  modified/new source files, including imported map/cloud assets.
- `docs/provenance/EXTENSION_MANIFEST.json`: hashes of the consolidated source,
  snapshots, assets and input data included by the integrity tool.
- `.local/backups/pre_migration/source_before_migration.tar.gz`: local recovery
  archive of all 465 original modified/new source files, before path changes.
- `.local/backups/pre_migration/manifest.json` and `tracked_changes.patch`:
  original paths, hashes and binary-capable tracked patch.

Recovery backups are ignored by Git and excluded from the normal shareable
archive. Keep a separate copy if disaster recovery is required beyond this
machine. The working functionality is also preserved in the consolidated
source; backups are not runtime dependencies.

## Recover an old source without overwriting the project

Extract to a separate temporary directory, then review/copy the required file:

```bash
mkdir -p /tmp/coordination_before_migration
tar -xzf .local/backups/pre_migration/source_before_migration.tar.gz \
  -C /tmp/coordination_before_migration
```

Do not extract that archive over the team's original folders. Use the restored
team checkout for baseline work and this extension for experimental work.

## Check isolation and restoration

```bash
.venv/bin/python run.py doctor
.venv/bin/python run.py test isolation
.venv/bin/python tools/verify_integrity.py --backup --upstream /path/to/CSCI-513
git -C /path/to/CSCI-513 diff --exit-code HEAD
```

The upstream integrity check compares file bytes against the recorded original
baseline, so it will intentionally report differences if the team later updates
that checkout. It does not modify the checkout.
