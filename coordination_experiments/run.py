#!/usr/bin/env python3
"""Run the standalone coordination lab from its source checkout."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent / 'src'))

if __name__ == '__main__':
    from coordination_lab.cli import main
    raise SystemExit(main())
