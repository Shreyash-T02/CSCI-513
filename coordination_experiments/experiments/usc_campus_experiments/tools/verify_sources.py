#!/usr/bin/env python3
"""Verify the recorded map, clouds, robot assets and frozen runtime snapshot."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
manifest = json.loads((ROOT / 'docs/SOURCE_MANIFEST.json').read_text())
failed = []
for entry in manifest['files']:
    path = ROOT / entry['path']
    if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != entry['sha256']:
        failed.append(entry['path'])
print(json.dumps({'checked': len(manifest['files']), 'mismatches': failed}))
raise SystemExit(bool(failed))
