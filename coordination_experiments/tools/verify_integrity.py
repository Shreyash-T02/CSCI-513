#!/usr/bin/env python3
"""Check recorded runtime/assets and, optionally, the restored parent checkout."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tarfile

ROOT = Path(__file__).resolve().parents[1]


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--upstream', type=Path, help='also compare this checkout against the recorded original baseline')
    parser.add_argument('--backup', action='store_true', help='also verify every original source in the local recovery archive')
    args = parser.parse_args()
    manifest = json.loads((ROOT / 'docs/provenance/EXTENSION_MANIFEST.json').read_text())
    failed = []
    for entry in manifest['files']:
        path = ROOT / entry['path']
        if not path.is_file() or digest(path) != entry['sha256']:
            failed.append(entry['path'])
    report = {'extension_files_checked': len(manifest['files']), 'mismatches': failed}
    if args.upstream:
        original = json.loads((ROOT / 'docs/provenance/UPSTREAM_BASELINE.json').read_text())
        changes = [e['path'] for e in original['tracked_files']
                   if not (args.upstream / e['path']).is_file()
                   or digest(args.upstream / e['path']) != e['sha256']]
        report['original_files_checked'] = len(original['tracked_files'])
        report['original_mismatches'] = changes
        failed.extend(changes)
    if args.backup:
        backup = ROOT / '.local/backups/pre_migration'
        original = json.loads((backup / 'manifest.json').read_text())
        expected = {e['path']: e['sha256'] for e in original['preserved_sources']}
        with tarfile.open(backup / 'source_before_migration.tar.gz') as archive:
            for member in archive:
                content = archive.extractfile(member).read()
                if hashlib.sha256(content).hexdigest() != expected.pop(member.name, None):
                    failed.append('backup:' + member.name)
        failed.extend('backup_missing:' + name for name in expected)
        report['backup_files_checked'] = len(original['preserved_sources'])
    report['pass'] = not failed
    print(json.dumps(report, indent=2))
    return int(bool(failed))


if __name__ == '__main__':
    raise SystemExit(main())
