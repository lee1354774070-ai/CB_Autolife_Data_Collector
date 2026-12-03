"""Installer safety tests. Never invoke Conda, pip, CUDA, ROS or networking."""
import contextlib
import fcntl
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts'))
import setup_collector_env as setup
import deploy_gpu
REAL_RUN = setup.run


class EnvironmentSetupTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.base = Path(self.directory.name)
        self.ros = self.base / 'setup.bash'
        self.ros.touch()
        self.prefix = self.base / 'envs' / 'test_collector'
        self.marker = self.base / 'envs' / '.collector-setup-test_collector.json'
        self.args = ['--package-access', 'site', '--name', 'test_collector', '--backend', 'cpu', '--ros-setup', str(self.ros)]
        self.stack = contextlib.ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
        self.stack.enter_context(patch.object(setup.platform, 'system', return_value='Linux'))
        self.stack.enter_context(patch.object(setup.platform, 'machine', return_value='x86_64'))
        self.stack.enter_context(patch.object(setup, 'conda_executable', return_value=self.base / 'bin/conda'))
        # Installer logic must not depend on the host /tmp filesystem capacity.
        self.stack.enter_context(patch.object(setup.shutil, 'disk_usage', return_value=Mock(free=100 * 1024**3)))
        self.output = self.stack.enter_context(patch.object(setup.subprocess, 'check_output', return_value=str(self.base)))
        self.policy = self.stack.enter_context(patch.object(setup, 'package_access', return_value='site'))
        self.calls = []
        self.runner = self.stack.enter_context(patch.object(setup, 'run', side_effect=self.command))
        self.routing = self.stack.enter_context(patch.object(
            setup.torch_download, 'install', side_effect=lambda _p, cmd, _f, env, run: run(cmd, env=env)))
        self.checker = self.stack.enter_context(patch.object(setup, 'check_environment'))
        self.profile = self.stack.enter_context(patch.object(setup, 'clone_profile', return_value={
            'torchaudio': False, 'pyarrow': '25.0.0', 'streamlit': None}))

    def command(self, command, **kwargs):
        self.calls.append([str(value) for value in command])
        if 'create' in command:
            (self.prefix / 'bin').mkdir(parents=True)
            (self.prefix / 'bin/python').touch()

    def test_dry_run_does_not_create_or_install(self):
        with contextlib.redirect_stdout(io.StringIO()) as log:
            setup.main(self.args + ['--dry-run'])
        self.assertIn('No probe in preview',log.getvalue())
        self.assertNotIn('--index-url',log.getvalue())
        self.assertFalse(self.prefix.parent.exists())
        self.runner.assert_not_called()
        self.checker.assert_not_called()
        self.routing.assert_not_called()

    def test_low_disk_space_stops_before_creating_environment(self):
        with patch.object(setup.shutil, 'disk_usage', return_value=Mock(free=1024)):
            with self.assertRaisesRegex(RuntimeError, 'GiB free'):
                setup.main(self.args)
        self.assertFalse(self.prefix.exists())
        self.assertFalse(self.marker.exists())
        self.runner.assert_not_called()

    def test_refuses_existing_unmanaged_environment(self):
        self.prefix.mkdir(parents=True)
        with self.assertRaisesRegex(RuntimeError, 'Target exists'):
            setup.main(self.args)
        self.runner.assert_not_called()
        self.assertFalse(self.marker.exists())

    def test_names_cannot_replace_existing_robot_environments(self):
        for name in ('base', 'lerobot', 'robot_env', 'robot_env_v3', 'cuda_env', '../other', '/tmp/test', 'name;exit'):
            with self.subTest(name=name), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                setup.parse_args(['--name', name])
        self.assertEqual(setup.parse_args(['--name', 'lerobot', '--check']).name, 'lerobot')

    def test_success_checks_before_publishing_ready(self):
        setup.main(self.args)
        self.routing.assert_called_once()
        self.checker.assert_called_once_with(self.prefix, 'cpu', self.ros, profile=None)
        state = json.loads(self.marker.read_text())
        self.assertEqual(state['status'], 'ready')
        self.assertEqual(state['spec']['prefix'], str(self.prefix))
        self.assertIn(f'LEROBOT_PY={self.prefix}/bin/python', self.calls[-1])
        self.assertIn('torch==2.7.1+cpu', self.calls[1])
        with self.assertRaisesRegex(RuntimeError, 'incomplete install'):
            setup.main(self.args + ['--resume'])

    def test_failure_is_resumable_but_does_not_reclone(self):
        def fail(command, **kwargs):
            self.command(command)
            if 'install' in command:
                raise subprocess.CalledProcessError(1, command)
        self.runner.side_effect = fail
        with self.assertRaises(subprocess.CalledProcessError):
            setup.main(self.args)
        self.assertEqual(json.loads(self.marker.read_text())['status'], 'failed')
        self.checker.assert_not_called()
        self.calls.clear()
        self.runner.side_effect = self.command
        setup.main(self.args + ['--resume'])
        self.assertTrue(all('create' not in command for command in self.calls))
        self.assertEqual(json.loads(self.marker.read_text())['status'], 'ready')

    def test_resume_rejects_unowned_or_changed_configuration(self):
        with self.assertRaisesRegex(RuntimeError, 'incomplete install'):
            setup.main(self.args + ['--resume'])
        self.checker.side_effect = RuntimeError('probe failed')
        with self.assertRaisesRegex(RuntimeError, 'probe failed'):
            setup.main(self.args)
        self.calls.clear()
        with patch.object(setup, 'choose_backend', return_value='nvjpeg'):
            with self.assertRaisesRegex(RuntimeError, 'identical options'):
                setup.main(self.args + ['--resume'])
        self.assertEqual(self.calls, [])

    def test_check_does_not_create_marker_or_set_variables(self):
        (self.prefix / 'bin').mkdir(parents=True)
        (self.prefix / 'bin/python').touch()
        setup.main(self.args + ['--check'])
        self.routing.assert_not_called()
        self.runner.assert_not_called()
        self.profile.assert_not_called()
        self.checker.assert_called_once()
        self.assertFalse(self.marker.exists())

    def test_missing_ros_and_symlink_target_fail_before_commands(self):
        self.ros.unlink()
        with self.assertRaisesRegex(RuntimeError, 'ROS setup not found'):
            setup.main(self.args)
        self.ros.touch()
        self.prefix.parent.mkdir()
        self.prefix.symlink_to(self.base)
        with self.assertRaisesRegex(RuntimeError, 'symlink'):
            setup.main(self.args)
        self.runner.assert_not_called()

    def test_clone_source_is_read_only_and_isolated(self):
        source = self.base / 'envs/lerobot'
        (source / 'bin').mkdir(parents=True)
        (source / 'bin/python').touch()
        self.output.side_effect = [str(self.base), '3.12']
        setup.main(self.args + ['--clone', 'lerobot'])
        self.assertNotIn('--offline', self.calls[0])
        self.assertEqual(self.calls[0][-2:], ['--clone', str(source)])
        self.assertTrue((source / 'bin/python').exists())
        self.assertTrue(all(str(source / 'bin/python') not in command for command in self.calls))

    def clone_fixture(self, *, site_offline=False):
        source = self.base / 'envs/robot_env_v3'
        (source / 'bin').mkdir(parents=True)
        (source / 'bin/python').write_text('vendor Python - never change')
        self.output.side_effect = lambda cmd, **kw: ('3.12' if '-c' in cmd else
                    json.dumps({'offline': site_offline}) if 'config' in cmd else str(self.base))
        return self.args + ['--clone', str(source)]

    def cold_cache(self, cmd, **kwargs):
        self.command(cmd, **kwargs)
        if '--offline' in cmd:
            raise setup.CloneCacheMiss('OfflineError: EnforceUnusedAdapter')

    def test_online_clone_is_one_normal_attempt_without_an_offline_failure(self):
        args = self.clone_fixture()
        self.runner.side_effect = self.cold_cache
        with patch('builtins.input', side_effect=AssertionError):
            setup.main(args)
        self.assertEqual(sum('create' in cmd for cmd in self.calls), 1)
        self.assertNotIn('--offline', self.calls[0])
        self.assertEqual((self.base / 'envs/robot_env_v3/bin/python').read_text(), 'vendor Python - never change')

    def test_offline_missing_cache_preserves_partial_without_online_retry(self):
        args = self.clone_fixture()
        self.policy.return_value = 'offline'
        self.runner.side_effect = self.cold_cache
        with patch('builtins.input', side_effect=AssertionError), self.assertRaisesRegex(RuntimeError, 'Offline cache incomplete'):
            setup.main(args)
        self.assertEqual(len(self.calls), 1)
        self.assertFalse(self.prefix.exists())
        self.assertEqual(json.loads(self.marker.read_text())['stage'], 'create')
        self.assertEqual(len(list(self.prefix.parent.glob('.collector-incomplete-*/prefix/bin/python'))), 1)
        self.calls.clear()
        self.runner.side_effect = self.command
        setup.main(args + ['--resume'])
        self.assertIn('--offline', self.calls[0])
        self.routing.assert_not_called()
        for cmd in self.calls[1:3]:
            self.assertIn('--no-index', cmd)
            self.assertIn('--no-deps', cmd)
            self.assertNotIn('--index-url', cmd)
        self.assertEqual(json.loads(self.marker.read_text())['status'], 'ready')

    def test_network_failure_is_not_retried_or_hidden(self):
        args = self.clone_fixture()
        self.runner.side_effect = subprocess.CalledProcessError(1, ['conda', 'create'])
        with self.assertRaises(subprocess.CalledProcessError):
            setup.main(args)
        self.assertEqual(self.runner.call_count, 1)
        self.checker.assert_not_called()
        self.assertFalse(self.prefix.exists())

    def test_367_v1_failed_marker_without_a_prefix_recovers_same_environment_name(self):
        args = self.clone_fixture()
        source = self.base / 'envs/robot_env_v3'
        cmds = setup.install_commands(self.base/'bin/conda', self.prefix, 'cpu', source)
        cmds[0].append('--offline')  # Exact original v1 manifest, not the new execution plan.
        v1 = dict(version=1, prefix=str(self.prefix), backend='cpu', clone=str(source),
                  ros_setup=str(self.ros.resolve()), commands=[list(map(str, cmd)) for cmd in cmds])
        setup.atomic_json(self.marker, {'spec': v1, 'status': 'failed'})
        setup.main(args + ['--resume'])
        self.assertNotIn('--offline', self.calls[0])
        record = json.loads(self.marker.read_text())
        self.assertEqual((record['status'], record['spec']['prefix']), ('ready', str(self.prefix)))

    def test_clone_pointing_back_to_vendor_python_never_runs_pip(self):
        args = self.clone_fixture()
        vendor = self.base/'envs/robot_env_v3/bin/python'
        def external_python(cmd, **kw):
            self.calls.append(list(cmd))
            (self.prefix/'bin').mkdir()
            (self.prefix/'bin/python').symlink_to(vendor)
        self.runner.side_effect = external_python
        with self.assertRaisesRegex(RuntimeError, 'expected Python'):
            setup.main(args)
        self.assertEqual(len(self.calls), 1)
        self.assertEqual(vendor.read_text(), 'vendor Python - never change')

    def test_interrupt_does_not_move_a_possibly_live_conda_prefix(self):
        args = self.clone_fixture()
        def interrupt(cmd, **kw):
            self.command(cmd)
            raise KeyboardInterrupt
        self.runner.side_effect = interrupt
        with self.assertRaises(KeyboardInterrupt):
            setup.main(args)
        self.assertTrue((self.prefix/'bin/python').exists())
        self.assertEqual(json.loads(self.marker.read_text())['stage'], 'create')
        with self.assertRaisesRegex(RuntimeError, 'incomplete install'):
            setup.main(args + ['--resume'])

    def test_direct_helper_does_not_authorize_downloads_implicitly(self):
        with patch('builtins.input', side_effect=AssertionError), patch.object(sys.stdin, 'isatty', return_value=False):
            with self.assertRaisesRegex(RuntimeError, 'confirmation'):
                setup.confirm_package_access('/conda', None, False)
        for answer, policy in [('download', 'site'), ('offline', 'offline'), ('', None)]:
            with patch.object(sys.stdin, 'isatty', return_value=True), patch('builtins.input', return_value=answer):
                if policy:
                    self.assertEqual(setup.confirm_package_access('/conda', None, False), policy)
                else:
                    with self.assertRaisesRegex(RuntimeError, 'Cancelled'):
                        setup.confirm_package_access('/conda', None, False)

    def test_unreadable_offline_policy_never_authorizes_an_install(self):
        from scripts.deploy_env_state import package_access
        for raw in ('{}', 'invalid JSON', '{"offline": "false"}'):
            self.output.return_value = raw
            with self.assertRaisesRegex(ValueError, 'no package operation'):
                package_access('/conda')

    def test_only_explicit_conda_cache_errors_are_collapsed(self):
        for text, error in [('OfflineError: EnforceUnusedAdapter called with url', setup.CloneCacheMiss),
                            ('Permission denied: /tmp/OfflineError/package', subprocess.CalledProcessError)]:
            with self.subTest(text=text), self.assertRaises(error):
                REAL_RUN([sys.executable, '-c', 'import sys; print(sys.argv[1], file=sys.stderr); sys.exit(1)', text],
                         diagnose_clone=True)

    def test_offline_probe_summarizes_cache_misses_but_never_masks_a_real_error(self):
        diagnostic = 'OfflineError: EnforceUnusedAdapter called with url https://mirror.invalid/pkg'
        for extra, error in [('', setup.CloneCacheMiss), ('PermissionError: [Errno 13] Permission denied', subprocess.CalledProcessError)]:
            with self.subTest(extra=extra):
                lines = (['\x1b[31m' + diagnostic + '\x1b[0m', setup.CACHE_DETAIL, ''] * 30) + ['progress is visible', extra]
                env = {**os.environ, 'FAKE_CONDA_OUTPUT': '\n'.join(lines)}
                with contextlib.redirect_stdout(io.StringIO()) as log, self.assertRaises(error):
                    REAL_RUN([sys.executable, '-c', 'import os,sys; print(os.environ["FAKE_CONDA_OUTPUT"]); sys.exit(1)'],
                             env=env, diagnose_clone=True)
                out = log.getvalue()
                self.assertNotIn(diagnostic, out)
                self.assertNotIn(setup.CACHE_DETAIL, out)
                self.assertIn('progress is visible', out)
                self.assertEqual(out.count('Some clone packages'), 0)
                self.assertLess(len(out.splitlines()), 8)
                if extra:
                    self.assertIn(extra, out)

    def test_wrong_python_clone_is_rejected_before_writes(self):
        source = self.base / 'envs/old_python'
        (source / 'bin').mkdir(parents=True)
        (source / 'bin/python').touch()
        self.output.side_effect = [str(self.base), '3.10']
        with self.assertRaisesRegex(RuntimeError, 'Python 3.12'):
            setup.main(self.args + ['--clone', 'old_python'])
        self.runner.assert_not_called()
        self.assertFalse(self.prefix.exists())
        self.assertFalse(self.marker.exists())

    def test_concurrent_install_is_rejected(self):
        self.marker.parent.mkdir()
        with self.marker.with_suffix('.lock').open('w') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            with self.assertRaisesRegex(RuntimeError, 'Another installer'):
                setup.main(self.args)
        self.runner.assert_not_called()

    def test_gpu_detection_requires_successful_device_query(self):
        with patch.dict(os.environ,CUDA_VISIBLE_DEVICES='0'), patch.object(setup.subprocess, 'run', return_value=Mock(returncode=0, stdout='RTX GPU, 570.10\n')):
            self.assertEqual(setup.choose_backend('auto'), 'nvjpeg')
        with patch.object(setup.subprocess, 'run', side_effect=FileNotFoundError), patch('deploy_gpu.nvidia_present',return_value=False):
            self.assertEqual(setup.choose_backend('auto'), 'cpu')
            with self.assertRaisesRegex(ValueError, 'not available'):
                setup.choose_backend('nvjpeg')
        with patch.object(setup.subprocess, 'run') as run:
            self.assertEqual(setup.choose_backend('cpu'), 'cpu')
            run.assert_not_called()
        with patch.object(setup.subprocess,'run',side_effect=FileNotFoundError), patch.object(deploy_gpu,'nvidia_present',return_value=True):
            with self.assertRaisesRegex(ValueError,'host driver'): setup.choose_backend('auto')
        with patch.dict(os.environ,CUDA_VISIBLE_DEVICES='-1'), patch.object(setup.subprocess,'run',return_value=Mock(returncode=0,stdout='GPU, 550.90\n')):
            with self.assertRaisesRegex(ValueError,'hidden'): setup.choose_backend('nvjpeg')

    def test_gpu_preflight_distinguishes_fixable_packages_from_unavailable_devices(self):
        for status, reason, expected in [('ok','',''), ('packages','CPU-only torch','CPU-only torch'),
                                         ('blocked','CUDA out of memory',None), ('unexpected','',None)]:
            with self.subTest(status=status), patch.object(deploy_gpu.subprocess,'run',return_value=Mock(stdout=json.dumps([status,reason]))):
                if expected is None:
                    with self.assertRaises(ValueError): deploy_gpu.probe_jpeg(self.prefix)
                else:
                    self.assertEqual(deploy_gpu.probe_jpeg(self.prefix),expected)
        with patch.object(deploy_gpu.subprocess,'run',side_effect=subprocess.TimeoutExpired('probe',30)):
            with self.assertRaisesRegex(ValueError,'timeout'): deploy_gpu.probe_jpeg(self.prefix)

    def test_gpu_package_plan_pins_both_install_steps(self):
        commands = setup.install_commands(Path('/conda'), Path('/env'), 'nvjpeg', None)
        for command in commands[1:]:
            self.assertIn('torch==2.7.1+cu126', command)
            self.assertIn('torchvision==0.22.1+cu126', command)
        self.assertIn('https://download.pytorch.org/whl/cu126', commands[1])
        self.assertIn('python=3.12', commands[0])


if __name__ == '__main__':
    unittest.main()
