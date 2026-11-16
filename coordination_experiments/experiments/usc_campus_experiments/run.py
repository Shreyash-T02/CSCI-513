#!/usr/bin/env python3
"""Standalone entry point; imports only code inside this experiment folder."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
sys.path[:0] = [str(ROOT / 'src'), str(ROOT / 'vendor')]

if __name__ == '__main__':
    from campus.cli import main
    raise SystemExit(main())
