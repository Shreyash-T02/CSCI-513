"""Ensure consolidated tools use their own dependencies and preserve entrypoints."""
import json
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]


def probe(code, directory):
    result = subprocess.run([sys.executable, '-c', code], cwd=directory,
                            capture_output=True, text=True)
    if result.returncode:
        raise AssertionError(result.stderr)
    return json.loads(result.stdout)


class IsolationTests(unittest.TestCase):
    def test_synthetic_uses_local_stack_and_local_robot_assets(self):
        paths = probe('import json,coord_scene,coord_core.agent,coord_ros.bridge,urdf_visuals; '
                      'print(json.dumps([coord_core.agent.__file__,coord_ros.bridge.__file__,str(urdf_visuals.SOURCE)]))',
                      ROOT / 'experiments/mujoco_experiments')
        for path in paths:
            self.assertTrue(Path(path).resolve().is_relative_to(ROOT), path)
            self.assertTrue(Path(path).exists(), path)
        self.assertIn('vendor/coord_stack', paths[0])

    def test_campus_keeps_its_recorded_runtime(self):
        paths = probe('import run,json,coord_core.agent; from campus.scene import ROOT; '
                      'print(json.dumps([coord_core.agent.__file__,str(ROOT)]))',
                      ROOT / 'experiments/usc_campus_experiments')
        for path in paths:
            self.assertTrue(Path(path).resolve().is_relative_to(ROOT / 'experiments/usc_campus_experiments'))

    def test_fastsim_default_config_is_local(self):
        paths = probe('import json; from coord_core.config import DEFAULT_PATH,load_params; '
                      'p=load_params(); print(json.dumps([str(DEFAULT_PATH),p.cbf.backend,p.vehicle.a_bound]))',
                      ROOT / 'vendor/coord_stack')
        self.assertTrue(Path(paths[0]).resolve().is_relative_to(ROOT))
        self.assertEqual(paths[1:], ['legacy', 3.7])

    def test_unified_launcher_forwards_existing_tool_help(self):
        for command in ('campus', 'graphics', 'synthetic', 'localization', 'bag', 'fastsim', 'cbf-trace', 'cbf-validate', 'import-scene'):
            with self.subTest(command=command):
                result = subprocess.run([sys.executable, str(ROOT / 'run.py'), command, '--help'],
                                        cwd='/tmp', capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn('usage:', result.stdout.lower())


if __name__ == '__main__':
    unittest.main()
