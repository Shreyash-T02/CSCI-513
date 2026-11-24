"""Select a working viewer OpenGL renderer before MuJoCo is imported.

Probes run in short-lived subprocesses: a bad graphics driver cannot take down
the launcher, and vendor selection happens before any GL library is loaded.
No rendering-quality, simulation or system settings are changed.
"""
from __future__ import annotations

import ctypes.util
import json
import os
from pathlib import Path
import subprocess
import sys

MODES = ('auto', 'system', 'nvidia')
NVIDIA = {'__NV_PRIME_RENDER_OFFLOAD': '1', '__GLX_VENDOR_LIBRARY_NAME': 'nvidia'}
OVERRIDES = ('__NV_PRIME_RENDER_OFFLOAD', '__GLX_VENDOR_LIBRARY_NAME',
             '__NV_PRIME_RENDER_OFFLOAD_PROVIDER', 'DRI_PRIME',
             'LIBGL_ALWAYS_SOFTWARE', 'LIBGL_ALWAYS_INDIRECT',
             'MESA_LOADER_DRIVER_OVERRIDE', 'GALLIUM_DRIVER')
SOFTWARE = ('llvmpipe', 'softpipe', 'swrast', 'software rasterizer',
            'swiftshader', 'gdi generic', 'microsoft basic render', 'lavapipe')


def probe(env):
    """Query the same GLFW/OpenGL stack as the viewer, without glxinfo or nvidia-smi."""
    try:
        result = subprocess.run([sys.executable, str(Path(__file__).resolve()), '--probe'],
                                env=dict(env), text=True, capture_output=True, timeout=8.)
        if result.returncode:
            return {'ok': False, 'error': (result.stderr.strip() or
                    f'OpenGL probe exited {result.returncode}')[-800:]}
        report = json.loads(result.stdout)
        if not isinstance(report, dict) or not isinstance(report.get('ok'), bool):
            raise ValueError('invalid graphics probe report')
        return report
    except subprocess.TimeoutExpired:
        return {'ok': False, 'error': 'OpenGL probe timed out after 8 seconds'}
    except (OSError, ValueError) as exc:
        return {'ok': False, 'error': str(exc)}


def has_nvidia():
    return (Path('/dev/nvidiactl').exists() or Path('/proc/driver/nvidia/version').is_file()
            or ctypes.util.find_library('GLX_nvidia') is not None)


def select_graphics(env=None, mode='auto', *, platform=None, probe_fn=None,
                    nvidia_available=None, dri_available=None):
    """Return an environment delta; preserve native drivers and explicit overrides."""
    if mode not in MODES:
        raise ValueError(f'Unknown graphics mode: {mode}')
    env = dict(os.environ if env is None else env)
    platform = sys.platform if platform is None else platform
    probe_fn = probe if probe_fn is None else probe_fn
    report = {'requested': mode, 'platform': platform, 'display': env.get('DISPLAY'),
              'environment': {}, 'attempts': [], 'selection': 'system'}

    def attempt(name, delta):
        candidate = {**env, **delta}
        found = probe_fn(candidate)
        report['attempts'].append({'candidate': name, **found})
        return found

    if mode == 'nvidia':
        if not platform.startswith('linux'):
            raise ValueError('--graphics nvidia is a Linux GLX offload option; use auto or system')
        found = attempt('nvidia', NVIDIA)
        if (not found.get('ok') or found.get('software', True)
                or 'nvidia' not in found.get('vendor', '').lower()):
            raise ValueError('NVIDIA OpenGL offload did not produce an NVIDIA hardware renderer. '
                             'Use --graphics auto/system to diagnose or fall back.')
        report.update(selection='nvidia', environment=dict(NVIDIA), renderer=found)
        return report

    native = attempt('system', {})
    explicit = [key for key in OVERRIDES if key in env]
    report['respected_overrides'] = explicit
    report['renderer'] = native
    if mode == 'system' or explicit or (native.get('ok') and not native.get('software', True)):
        return report
    # Apple, Intel, AMD and Windows normally use their native drivers. Only Linux
    # gets vendor/offload alternatives, and only after the native probe failed
    # or reported a known software rasterizer.
    if platform.startswith('linux'):
        nvidia_available = has_nvidia() if nvidia_available is None else nvidia_available
        dri_available = Path('/dev/dri').is_dir() if dri_available is None else dri_available
        alternatives = []
        if nvidia_available:
            alternatives.append(('nvidia', NVIDIA))
        if dri_available:
            alternatives.append(('mesa_offload', {'DRI_PRIME': '1'}))
        for name, delta in alternatives:
            found = attempt(name, delta)
            vendor_matches = name != 'nvidia' or 'nvidia' in found.get('vendor', '').lower()
            if found.get('ok') and not found.get('software', True) and vendor_matches:
                report.update(selection=name, environment=dict(delta), renderer=found)
                return report
    # An unavailable probe must not break an otherwise working native viewer.
    # A software-only computer still runs at the same visual quality.
    report['selection'] = 'software_fallback' if native.get('ok') else 'system_unverified'
    return report


def prepare_viewer_environment(env=None, mode='auto', *, announce=True):
    target = os.environ if env is None else env
    report = select_graphics(target, mode)
    target.update(report['environment'])
    if announce:
        renderer = report['renderer']
        label = renderer.get('renderer', 'renderer could not be probed')
        print(f'[graphics] {label} ({report["selection"]})', file=sys.stderr, flush=True)
        if renderer.get('software'):
            print('[graphics] Software OpenGL is active; visual quality is unchanged. '
                  'Run "run.py graphics" for details.', file=sys.stderr, flush=True)
    return report


def _probe_current_process():
    """An invisible 64x64 context. No scene, assets or simulation are loaded."""
    try:
        import ctypes
        import glfw
        errors = []
        glfw.set_error_callback(lambda code, description: errors.append(
            description.decode(errors='replace') if isinstance(description, bytes) else str(description)))
        if not glfw.init():
            return {'ok': False, 'error': '; '.join(errors) or 'GLFW initialization failed'}
        window = None
        try:
            glfw.window_hint(glfw.VISIBLE, glfw.FALSE)
            window = glfw.create_window(64, 64, 'OpenGL diagnostic', None, None)
            if not window:
                return {'ok': False, 'error': '; '.join(errors) or 'OpenGL context creation failed'}
            glfw.make_context_current(window)
            address = glfw.get_proc_address('glGetString')
            if not address:
                return {'ok': False, 'error': 'OpenGL glGetString is unavailable'}
            get_string = ctypes.CFUNCTYPE(ctypes.c_char_p, ctypes.c_uint)(address)
            def read(key):
                value = get_string(key)
                return value.decode(errors='replace') if value else ''
            renderer, vendor, version = read(0x1F01), read(0x1F00), read(0x1F02)
            if not renderer:
                return {'ok': False, 'error': 'OpenGL returned no renderer string'}
            return {'ok': True, 'renderer': renderer, 'vendor': vendor, 'version': version,
                    'software': any(word in renderer.lower() for word in SOFTWARE)}
        finally:
            if window:
                glfw.destroy_window(window)
            glfw.terminate()
    except Exception as exc:
        return {'ok': False, 'error': f'{type(exc).__name__}: {exc}'}


if __name__ == '__main__':
    if sys.argv[1:] != ['--probe']:
        raise SystemExit('Use run.py graphics or campus --mode graphics')
    print(json.dumps(_probe_current_process()))
