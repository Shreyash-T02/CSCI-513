"""Portable renderer selection without depending on the test machine's GPU."""
import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
PATH = ROOT / 'experiments/usc_campus_experiments/src/campus/graphics.py'
spec = importlib.util.spec_from_file_location('graphics_policy_test', PATH)
graphics = importlib.util.module_from_spec(spec)
spec.loader.exec_module(graphics)

CPU = {'ok': True, 'renderer': 'llvmpipe', 'vendor': 'Mesa', 'software': True}
NVIDIA = {'ok': True, 'renderer': 'RTX 5080', 'vendor': 'NVIDIA Corporation', 'software': False}
AMD = {'ok': True, 'renderer': 'AMD Radeon', 'vendor': 'AMD', 'software': False}
FAILED = {'ok': False, 'error': 'No compatible context'}


class GraphicsTests(unittest.TestCase):
    def select(self, responses, **kwargs):
        probe = Mock(side_effect=responses)
        options = dict(env={}, platform='linux', probe_fn=probe,
                       nvidia_available=True, dri_available=True)
        options.update(kwargs)
        return graphics.select_graphics(**options), probe

    def test_native_intel_amd_nvidia_are_preserved(self):
        for vendor in ('Intel', 'AMD', 'NVIDIA Corporation'):
            with self.subTest(vendor=vendor):
                report, probe = self.select([{**AMD, 'vendor': vendor}])
                self.assertEqual(report['environment'], {})
                self.assertEqual(report['selection'], 'system')
                self.assertEqual(probe.call_count, 1)

    def test_software_native_switches_only_after_successful_nvidia_probe(self):
        original = {'DISPLAY': ':3', 'EXPERIMENT': 'unchanged'}
        report, probe = self.select([CPU, NVIDIA], env=original)
        self.assertEqual(report['selection'], 'nvidia')
        self.assertEqual(report['environment'], graphics.NVIDIA)
        self.assertNotIn('__GLX_VENDOR_LIBRARY_NAME', original)
        self.assertEqual(probe.call_args_list[1].args[0]['EXPERIMENT'], 'unchanged')

    def test_failed_nvidia_can_use_mesa_offload_without_nvidia_settings_leaking(self):
        report, probe = self.select([CPU, FAILED, AMD])
        self.assertEqual(report['environment'], {'DRI_PRIME': '1'})
        self.assertEqual(report['selection'], 'mesa_offload')
        self.assertNotIn('__GLX_VENDOR_LIBRARY_NAME', probe.call_args_list[2].args[0])

    def test_software_only_machine_keeps_native_quality_and_environment(self):
        report, probe = self.select([CPU], nvidia_available=False, dri_available=False)
        self.assertEqual(report['environment'], {})
        self.assertEqual(report['selection'], 'software_fallback')
        self.assertEqual(probe.call_count, 1)

    def test_no_offload_hacks_on_windows_or_macos(self):
        for platform in ('win32', 'darwin'):
            with self.subTest(platform=platform):
                report, probe = self.select([CPU], platform=platform)
                self.assertEqual(report['environment'], {})
                self.assertEqual(probe.call_count, 1)

    def test_explicit_user_overrides_are_respected(self):
        for key in graphics.OVERRIDES:
            with self.subTest(key=key):
                report, probe = self.select([CPU], env={key: '1'})
                self.assertEqual(report['environment'], {})
                self.assertIn(key, report['respected_overrides'])
                self.assertEqual(probe.call_count, 1)

    def test_system_override_disables_auto_selection(self):
        report, probe = self.select([CPU], mode='system')
        self.assertEqual(report['selection'], 'system')
        self.assertEqual(report['environment'], {})
        self.assertEqual(probe.call_count, 1)

    def test_forced_nvidia_requires_actual_working_nvidia_renderer(self):
        for response in (FAILED, CPU, AMD):
            with self.subTest(response=response):
                with self.assertRaisesRegex(ValueError, 'did not produce'):
                    self.select([response], mode='nvidia')
        report, _ = self.select([NVIDIA], mode='nvidia')
        self.assertEqual(report['environment'], graphics.NVIDIA)

    def test_forced_nvidia_rejected_on_non_linux(self):
        with self.assertRaisesRegex(ValueError, 'Linux GLX'):
            self.select([], platform='darwin', mode='nvidia')

    def test_driver_ignoring_nvidia_request_is_not_misidentified(self):
        report, _ = self.select([CPU, AMD], dri_available=False)
        self.assertEqual(report['selection'], 'software_fallback')
        self.assertEqual(report['environment'], {})

    def test_failed_native_context_can_recover_with_hardware_offload(self):
        report, _ = self.select([FAILED, NVIDIA])
        self.assertEqual(report['selection'], 'nvidia')

    def test_all_context_failures_leave_os_default_available(self):
        report, _ = self.select([FAILED, FAILED, FAILED])
        self.assertEqual(report['selection'], 'system_unverified')
        self.assertEqual(report['environment'], {})

    def test_probe_timeout_does_not_hang_launcher(self):
        with patch.object(graphics.subprocess, 'run', side_effect=subprocess.TimeoutExpired('probe', 8)):
            report = graphics.probe({})
        self.assertFalse(report['ok'])
        self.assertIn('timed out', report['error'])

    def test_probe_driver_crash_is_contained_in_child(self):
        result = subprocess.CompletedProcess([], -11, '', 'driver crash')
        with patch.object(graphics.subprocess, 'run', return_value=result):
            report = graphics.probe({})
        self.assertFalse(report['ok'])
        self.assertIn('driver crash', report['error'])

    def test_malformed_probe_output_is_handled(self):
        result = subprocess.CompletedProcess([], 0, 'not JSON', '')
        with patch.object(graphics.subprocess, 'run', return_value=result):
            self.assertFalse(graphics.probe({})['ok'])

    def test_apply_changes_only_selected_environment_keys(self):
        env = {'DISPLAY': ':3', 'CUDA_VISIBLE_DEVICES': '1', 'MUJOCO_GL': 'glfw'}
        with patch.object(graphics, 'probe', side_effect=[CPU, NVIDIA]), \
                patch.object(graphics, 'has_nvidia', return_value=True):
            graphics.prepare_viewer_environment(env, announce=False)
        self.assertEqual(env['CUDA_VISIBLE_DEVICES'], '1')
        self.assertEqual(env['MUJOCO_GL'], 'glfw')
        self.assertEqual(env['__GLX_VENDOR_LIBRARY_NAME'], 'nvidia')

    def test_non_viewer_commands_do_not_probe_graphics(self):
        sys.path.insert(0, str(ROOT / 'src'))
        from coordination_lab import cli
        with patch.object(cli.subprocess, 'run', return_value=Mock(returncode=0)), \
                patch('coordination_lab.graphics.prepare_viewer_environment') as prepare:
            cli.execute(cli.COMMANDS['synthetic'], ['--help'])
            prepare.assert_not_called()

    def test_synthetic_viewer_receives_selection_before_import_and_keeps_scene_flags(self):
        sys.path.insert(0, str(ROOT / 'src'))
        from coordination_lab import cli
        def prepare(env, mode):
            self.assertEqual(mode, 'nvidia')
            env.update(graphics.NVIDIA)
        with patch.object(cli.subprocess, 'run', return_value=Mock(returncode=0)) as launch, \
                patch('coordination_lab.graphics.prepare_viewer_environment', side_effect=prepare):
            cli.execute(cli.COMMANDS['synthetic'], ['--viewer', '--graphics=nvidia', '--scene', 'intersection'])
        arguments, options = launch.call_args.args[0], launch.call_args.kwargs
        self.assertIn('--viewer', arguments)
        self.assertIn('intersection', arguments)
        self.assertFalse(any(arg.startswith('--graphics') for arg in arguments))
        self.assertEqual(options['env']['__GLX_VENDOR_LIBRARY_NAME'], 'nvidia')

    def test_macos_viewer_uses_mjpython(self):
        sys.path.insert(0, str(ROOT / 'src'))
        from coordination_lab import cli
        with patch.object(cli.sys, 'platform', 'darwin'), \
                patch.object(cli.Path, 'is_file', return_value=True), \
                patch.object(cli.subprocess, 'run', return_value=Mock(returncode=0)) as launch:
            cli.execute(cli.COMMANDS['campus'], ['--viewer'])
        self.assertEqual(Path(launch.call_args.args[0][0]).name, 'mjpython')
