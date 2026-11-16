#!/usr/bin/env python3
"""Export all sources/assets/input data without environments or generated output."""
import argparse
from pathlib import Path
import tarfile

ROOT = Path(__file__).resolve().parents[1]
EXCLUDED = {'.venv', '.venv-ros', '.local', '.build', '__pycache__', '.pytest_cache',
            '.git', 'results', 'dist', 'build', 'install', 'log'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=ROOT / 'results/coordination_experiments.tar.gz')
    args = parser.parse_args()
    output = args.out.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    # Prune large environments instead of traversing them before filtering.
    import os
    with tarfile.open(output, 'w:gz') as archive:
        for directory, directories, files in os.walk(ROOT):
            directories[:] = sorted(d for d in directories if d not in EXCLUDED and not d.endswith('.egg-info'))
            for name in sorted(files):
                path = Path(directory) / name
                if path.resolve() == output or path.suffix == '.pyc':
                    continue
                archive.add(path, arcname=str(Path(ROOT.name) / path.relative_to(ROOT)), recursive=False)
    print(f'{output} ({output.stat().st_size / 1024**2:.1f} MiB)')


if __name__ == '__main__':
    main()
