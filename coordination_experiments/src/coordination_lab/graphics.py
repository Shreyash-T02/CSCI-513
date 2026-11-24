"""Reuse the standalone campus renderer selector without importing its runtime."""
import importlib.util
from pathlib import Path


def prepare_viewer_environment(env, mode='auto'):
    path = (Path(__file__).resolve().parents[2] /
            'experiments/usc_campus_experiments/src/campus/graphics.py')
    spec = importlib.util.spec_from_file_location('_coord_graphics_selector', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.prepare_viewer_environment(env, mode)
