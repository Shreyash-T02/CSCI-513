#!/usr/bin/env bash
# Local desktop setup. ROS Humble/Jetson retains its dedicated hardware workflow.
set -euo pipefail
cd "$(dirname "$0")/.."
lab_python="${LAB_PYTHON:-python3.10}"
"$lab_python" -m venv .venv
.venv/bin/python -m pip install -r requirements-lock.txt
.venv/bin/python -m pip install --no-deps --no-build-isolation -e .
.venv/bin/python run.py doctor
