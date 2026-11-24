"""One command interface for simulation, localization, analysis and validation."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import importlib.metadata
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
STACK = ROOT / 'vendor/coord_stack'
EXPERIMENTS = ROOT / 'experiments'
SYNTHETIC = EXPERIMENTS / 'mujoco_experiments'
CAMPUS = EXPERIMENTS / 'usc_campus_experiments'
LOCALIZATION = EXPERIMENTS / 'gtsam_experiments'


@dataclass(frozen=True)
class Command:
    cwd: Path
    arguments: tuple[str, ...]
    description: str


COMMANDS = {
    'campus': Command(CAMPUS, ('run.py',), 'USC map, clouds and three-car scenarios'),
    'graphics': Command(CAMPUS, ('run.py', '--mode', 'graphics'), 'Diagnose automatic viewer GPU selection'),
    'synthetic': Command(SYNTHETIC, ('run_scenarios.py',), 'Original four three-car scenarios'),
    'prototype': Command(SYNTHETIC, ('run_scene.py',), 'Two-car geometry/scripted-motion prototype'),
    'import-scene': Command(SYNTHETIC, ('import_scene.py',), 'Import registered cloud/mesh geometry'),
    'inspect-recording': Command(SYNTHETIC, ('inspect_recording.py',), 'Inspect ROS 1 bag chunks'),
    'localization': Command(LOCALIZATION, ('pose_graph.py',), 'GTSAM pose graph and synthetic demo'),
    'bag': Command(LOCALIZATION, ('bag_tools.py',), 'Inspect/export ROS recordings'),
    'localization-replay': Command(LOCALIZATION, ('replay_hardware.py',), 'Replay localization sensor data'),
    'localization-live': Command(LOCALIZATION, ('live_node.py',), 'Live ROS 2 localization; requires Humble'),
    'localization-smoke': Command(LOCALIZATION, ('ros_smoke_test.py',), 'ROS 2 localization smoke check'),
    'fastsim': Command(STACK, ('-m', 'fastsim.run'), 'Path simulator and controller ablations'),
    'sweep': Command(STACK, ('-m', 'fastsim.run_sweep'), 'Seeded simulation parameter sweeps'),
    'replay': Command(STACK, ('-m', 'fastsim.replay'), 'Replay a saved FastSim sweep row'),
    'cbf-validate': Command(STACK, ('-m', 'fastsim.validate_cbf'), 'Compare experimental and legacy CBFs'),
    'cbf-trace': Command(STACK, ('-m', 'fastsim.investigate_cbf'), 'Trace blocking constraints and lock events'),
    'lockcheck': Command(STACK, ('-m', 'verification.lockcheck'), 'Bounded scheduler model checking'),
    'hardware-report': Command(STACK, ('-m', 'hwid.report'), 'Offline hardware identification from bags'),
}


def environment():
    env = os.environ.copy()
    # Select our snapshot explicitly, independent of the host repository or shell.
    env['PYTHONPATH'] = os.pathsep.join((str(STACK), str(STACK / 'ros2_ws/src/coord_ros')))
    env['PYTHONDONTWRITEBYTECODE'] = '1'
    env.setdefault('MPLBACKEND', 'Agg')
    return env


def execute(command, arguments=()):
    env = environment()
    if (command.cwd != CAMPUS and '--viewer' in arguments
            and not any(arg in arguments for arg in ('--help', '-h'))):
        # Campus also supports its standalone entrypoint and selects before its
        # own imports. Other visual tools receive the environment before launch.
        options = argparse.ArgumentParser(add_help=False)
        options.add_argument('--graphics', choices=('auto', 'system', 'nvidia'),
                             default=env.get('COORD_GRAPHICS', 'auto'))
        graphics, arguments = options.parse_known_args(arguments)
        from .graphics import prepare_viewer_environment
        try:
            prepare_viewer_environment(env, graphics.graphics)
        except ValueError as exc:
            print(f'Graphics selection failed: {exc}', file=sys.stderr)
            return 2
    interpreter = sys.executable
    if (sys.platform == 'darwin' and '--viewer' in arguments
            and not any(arg in arguments for arg in ('--help', '-h'))):
        # MuJoCo's passive viewer requires its main-thread launcher on macOS.
        mjpython = Path(sys.executable).with_name('mjpython')
        if not mjpython.is_file():
            print('macOS viewer requires mjpython from the MuJoCo installation.', file=sys.stderr)
            return 2
        interpreter = str(mjpython)
    return subprocess.run([interpreter, *command.arguments, *arguments],
                          cwd=command.cwd, env=env).returncode


def test_suites(arguments):
    parser = argparse.ArgumentParser(prog='coord-lab test')
    parser.add_argument('suite', choices=('all', 'core', 'synthetic', 'campus', 'localization', 'isolation'), default='all', nargs='?')
    parser.add_argument('--quick', action='store_true', help='exclude slow-marked core acceptance checks')
    args = parser.parse_args(arguments)
    suites = {
        'core': Command(STACK, ('-m', 'pytest', '-q', '-rx', 'tests'), 'Control stack'),
        'synthetic': Command(SYNTHETIC, ('-m', 'unittest', 'discover', '-s', '.', '-p', 'test_*.py', '-v'), 'Synthetic scenes'),
        'campus': Command(CAMPUS, ('-m', 'unittest', 'discover', '-s', 'tests', '-v'), 'Campus integration'),
        'localization': Command(LOCALIZATION, ('-m', 'unittest', 'discover', '-s', '.', '-p', 'test_*.py', '-v'), 'Localization'),
        'isolation': Command(ROOT, ('-m', 'unittest', 'discover', '-s', 'tests', '-v'), 'Extension isolation'),
    }
    failures = []
    for name in suites if args.suite == 'all' else (args.suite,):
        print(f'Running {name} checks', flush=True)
        extra = ('-m', 'not slow') if name == 'core' and args.quick else ()
        if execute(suites[name], extra):
            failures.append(name)
    print(json.dumps({'failed_suites': failures}), flush=True)
    return bool(failures)


def doctor():
    packages, missing = {}, []
    for name in ('numpy', 'mujoco', 'gtsam', 'scipy', 'rosbags', 'trimesh', 'pandas', 'pyarrow', 'matplotlib', 'pytest'):
        try:
            packages[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            missing.append(name)
    probe = subprocess.run([sys.executable, '-c',
        'import json,coord_core.agent,coord_ros.bridge,fastsim.world; '
        'print(json.dumps({m.__name__:m.__file__ for m in (coord_core.agent,coord_ros.bridge,fastsim.world)}))'],
        cwd=STACK, env=environment(), capture_output=True, text=True)
    origins = json.loads(probe.stdout) if probe.returncode == 0 else {'error': probe.stderr}
    isolated = probe.returncode == 0 and all(Path(p).resolve().is_relative_to(STACK) for p in origins.values())
    print(json.dumps({'root': str(ROOT), 'python': sys.executable, 'packages': packages,
                      'missing': missing, 'runtime_imports': origins,
                      'runtime_isolated': isolated, 'ros_distro': os.environ.get('ROS_DISTRO'),
                      'hardware_connected': False}, indent=2))
    return int(bool(missing) or not isolated)


def main(argv=None):
    arguments = list(sys.argv[1:] if argv is None else argv)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', nargs='?', choices=(*COMMANDS, 'test', 'doctor'))
    parser.epilog = '\n'.join(f'{name}: {command.description}' for name, command in COMMANDS.items())
    parser.formatter_class = argparse.RawDescriptionHelpFormatter
    if not arguments or arguments[0] in ('-h', '--help'):
        parser.print_help()
        return 0
    name, *rest = arguments
    if rest[:1] == ['--']:
        rest = rest[1:]
    if name == 'test':
        return int(test_suites(rest))
    if name == 'doctor':
        return doctor()
    if name not in COMMANDS:
        parser.error(f'unknown command: {name}')
    return execute(COMMANDS[name], rest)
