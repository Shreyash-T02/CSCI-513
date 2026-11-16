#!/usr/bin/env python3
"""Explicitly refresh source/asset checksums after a reviewed experiment change."""
import hashlib
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'docs/provenance/EXTENSION_MANIFEST.json'
EXCLUDED = {'.venv', '.venv-ros', '.local', '.build', '__pycache__', '.pytest_cache',
            '.git', 'results', 'dist', 'build', 'install', 'log'}
OPTIONAL_LOCAL_DATA = {Path('experiments/gtsam_experiments/data'),
                       Path('experiments/mujoco_experiments/data'),
                       Path('experiments/mujoco_experiments/scenes/generated')}

files = []
for directory, directories, names in os.walk(ROOT):
    directories[:] = sorted(d for d in directories if d not in EXCLUDED and not d.endswith('.egg-info')
                             and (Path(directory) / d).relative_to(ROOT) not in OPTIONAL_LOCAL_DATA)
    for name in sorted(names):
        path = Path(directory) / name
        if path == OUTPUT or path.suffix == '.pyc':
            continue
        digest = hashlib.sha256()
        with path.open('rb') as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(chunk)
        files.append({'path': str(path.relative_to(ROOT)), 'bytes': path.stat().st_size,
                      'sha256': digest.hexdigest()})
OUTPUT.parent.mkdir(parents=True, exist_ok=True)
OUTPUT.write_text(json.dumps({'baseline_commit':
                              json.loads((ROOT / 'docs/provenance/UPSTREAM_BASELINE.json').read_text())['commit'],
                              'files': files}, indent=2) + '\n')
print(f'Recorded {len(files)} source/asset files in {OUTPUT}')
