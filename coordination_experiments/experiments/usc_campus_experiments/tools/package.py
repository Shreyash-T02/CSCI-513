#!/usr/bin/env python3
"""Package the complete standalone sources/assets/clouds, excluding local outputs."""
import argparse
from pathlib import Path
import tarfile

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=ROOT / 'results/usc_campus_experiments.tar.gz')
    args = parser.parse_args()
    output = args.out.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    with tarfile.open(output, 'w:gz') as archive:
        for path in sorted(ROOT.rglob('*')):
            relative = path.relative_to(ROOT)
            if any(p in ('.venv', 'results', '__pycache__', '.git', '.pytest_cache') for p in relative.parts):
                continue
            if path.is_file() and path.resolve() != output and path.suffix != '.pyc':
                archive.add(path, arcname=str(Path(ROOT.name) / relative), recursive=False)
    print(f'{output} ({output.stat().st_size / 1024**2:.1f} MiB)')


if __name__ == '__main__':
    main()
