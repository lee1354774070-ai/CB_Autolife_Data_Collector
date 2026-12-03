"""Offline 367 regression: real pip and small metadata fixtures, not CUDA or a robot."""
import contextlib
import io
import json
import os
from pathlib import Path
from subprocess import CalledProcessError, run
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch
import venv
from zipfile import ZipFile

from scripts import _clone_packages as wheels, setup_collector_env as setup


class ClonePinTests(unittest.TestCase):
    def test_streamlit_constraints_not_just_package_presence(self):
        for reqs, expected in (([], '25.0.0'), (['pyarrow>=10,<27'], '25.0.0'),
                              (['pyarrow!=25.0.0,<27,>=10.0.1'], '25.0.1'),
                              (['pyarrow!=25.0.0; extra=="dev"'], '25.0.0')):
            with self.subTest(reqs=reqs):
                profile = wheels.select_profile(False, Mock(version='1.66.1', requires=reqs))
                self.assertEqual(profile, dict(torchaudio=False, streamlit='1.66.1', pyarrow=expected))
        self.assertEqual(wheels.select_profile(False, None),
                         dict(torchaudio=False, streamlit=None, pyarrow='25.0.0'))
        with self.assertRaisesRegex(ValueError, 'neither supported'):
            wheels.select_profile(False, Mock(version='1', requires=['pyarrow<20']))

    def test_resume_after_uninstall_keeps_planned_pins_and_rejects_drift(self):
        web = Mock(version='1.66.1', requires=['pyarrow!=25.0.0'])
        plan = wheels.select_profile(True, web)
        self.assertEqual(wheels.select_profile(False, None, plan), plan)
        for changed, saved in ((Mock(version='1.67.0', requires=[]), plan),
                               (web, dict(plan, torchaudio=False)), (None, dict(plan, pyarrow='1000'))):
            with self.subTest(saved=saved), self.assertRaises(ValueError):
                wheels.select_profile(True, changed, saved)

    def test_cpu_and_gpu_pins_in_both_resolvers_only_for_inherited_packages(self):
        for backend, flavor in (('cpu', 'cpu'), ('nvjpeg', 'cu126')):
            for audio in (False, True):
                profile = wheels.select_profile(audio, None)
                cmds = setup.install_commands('conda', Path('/private'), backend, Path('/vendor'), profile=profile)
                for cmd in cmds[1:]:
                    self.assertEqual(f'torchaudio==2.7.1+{flavor}' in cmd, audio)
                    self.assertIn(f'torch==2.7.1+{flavor}', cmd)
                    self.assertIn(f'torchvision==0.22.1+{flavor}', cmd)
                self.assertIn('pyarrow==25.0.0', cmds[2])
                self.assertFalse(any(str(arg).startswith('streamlit') for arg in cmds[2]))


def wheel(directory, pin, *requires):
    name, version = pin.split('==')
    stem = f'{name.replace("-", "_")}-{version}'
    info = stem + '.dist-info/'
    files = {info + 'METADATA': f'Metadata-Version: 2.1\nName: {name}\nVersion: {version}\n' +
             ''.join(f'Requires-Dist: {r}\n' for r in requires),
             info + 'WHEEL': 'Wheel-Version: 1.0\nRoot-Is-Purelib: true\nTag: py3-none-any\n'}
    files[info + 'RECORD'] = ''.join(f'{f},,\n' for f in [*files, info + 'RECORD'])
    with ZipFile(directory / (stem + '-py3-none-any.whl'), 'w') as z:
        for key, value in files.items():
            z.writestr(key, value)


@unittest.skipUnless(sys.version_info[:2] == (3, 12), 'deployment requires Jazzy Python 3.12')
class OldReceiptPipTests(unittest.TestCase):
    def test_resume_real_pip_without_recloning_or_editing_vendor(self):
        with tempfile.TemporaryDirectory() as tmp, contextlib.ExitStack() as ctx:
            base = Path(tmp)
            original = base / 'envs/collector'
            prefix = original.with_name('collector_retry')
            vendor = original.with_name('robot_env_v3')
            venv.EnvBuilder(with_pip=False, symlinks=False).create(vendor)
            venv.EnvBuilder(with_pip=True, symlinks=False).create(prefix)
            sentinel = vendor / 'factory-sdk'
            sentinel.write_text('factory')
            def snapshot():
                return {str(p.relative_to(vendor)): (p.stat().st_size, p.stat().st_mtime_ns)
                        for p in vendor.rglob('*') if p.is_file()}
            before = snapshot()
            ros = base / 'setup.bash'
            ros.touch()
            conda = base / 'conda'
            # A second clone, even if attempted by mistake, cannot succeed.
            conda.write_text('#!/bin/sh\ncase "$1 $2" in "config --show") echo \'{"offline":false}\';; "info --base") dirname "$0";; "env config") exit 0;; *) exit 91;; esac\n')
            conda.chmod(0o700)
            house = base / 'wheels'
            house.mkdir()
            py = str(prefix / 'bin/python')
            pip = [py, '-m', 'pip', 'install', '--no-cache-dir', '--disable-pip-version-check']
            old_torch = ['torch==2.7.1+cu126', 'torchvision==0.22.1+cu126']
            old_core = ['lerobot==0.6.0', 'datasets==4.8.5', 'pyarrow==25.0.0', 'av==15.1.0',
                        'numpy==2.2.6', 'opencv-python-headless==4.13.0.92']
            # Literal old command manifest; generating it with new code would mask incompatibility.
            spec = dict(version=1, backend='nvjpeg', prefix=str(prefix), clone=str(vendor), ros_setup=str(ros),
                        commands=[[str(conda), 'create', '-y', '-p', str(prefix), '--clone', str(vendor), '--offline'],
                                  pip + old_torch + ['--index-url', 'https://download.pytorch.org/whl/cu126'],
                                  pip + old_core + old_torch])
            marker = setup.marker_for(prefix)
            setup.atomic_json(marker, dict(status='failed', stage='packages', spec=spec,
                              prefix_id=setup.prefix_id(prefix), recovery_for=str(original)))
            for pin in [*old_torch, *old_core, 'pyarrow==25.0.1']:
                wheel(house, pin)
            wheel(house, 'torchaudio==2.9.1+cu130', 'torch==2.9.1')
            wheel(house, 'torchaudio==2.7.1+cu126', 'torch==2.7.1')
            wheel(house, 'streamlit==1.66.1', 'pyarrow!=25.0.0,<27,>=10.0.1')
            wheel(house, 'unrelated==1', 'missing-dependency')
            ctx.enter_context(patch.dict(os.environ, PIP_NO_INDEX='1', PIP_FIND_LINKS=str(house),
                                         PIP_CONFIG_FILE=os.devnull, PIP_DISABLE_PIP_VERSION_CHECK='1'))
            run(pip + ['--no-deps', *old_torch, 'pyarrow==25.0.0', 'streamlit', 'torchaudio==2.9.1+cu130',
                       'unrelated'], check=True, capture_output=True)
            check = [py, '-I', '-B', '-m', 'pip', 'check']
            initial = run(check, text=True, capture_output=True)
            self.assertNotEqual(initial.returncode, 0)
            self.assertIn('torchaudio 2.9.1+cu130', initial.stdout)
            self.assertIn('streamlit 1.66.1', initial.stdout)

            args = ['--package-access', 'site', '--conda', str(conda), '--resume', '--clone', str(vendor), '--name', prefix.name,
                    '--ros-setup', str(ros), '--backend', 'nvjpeg', '--recovery-for', str(original)]
            expected = dict(torchaudio=True, streamlit='1.66.1', pyarrow='25.0.1')
            probes = []
            def quiet(command, *, env=None):
                if 'collector-env-check' in command:  # Marker wheels have no native code or ROS.
                    probes.append(json.loads(command[-1]))
                    return
                if 'install' in command:
                    self.assertEqual(command[command.index('--prefix') + 1], prefix)
                    self.assertNotIn('PIP_TARGET', env)
                return run(command, env=env, check=True, capture_output=True)
            ctx.enter_context(patch.object(setup, 'run', side_effect=quiet))
            ctx.enter_context(patch.object(setup, 'choose_backend', return_value='nvjpeg'))
            ctx.enter_context(patch.object(setup.shutil, 'disk_usage', return_value=Mock(free=32*1024**3)))
            ctx.enter_context(patch.object(setup, 'create_environment', side_effect=AssertionError('reclone')))
            ctx.enter_context(contextlib.redirect_stdout(io.StringIO()))
            with patch.dict(os.environ, PIP_TARGET=str(vendor)), self.assertRaises(CalledProcessError):
                setup.main(args)
            still_bad = run(check, capture_output=True, text=True)
            self.assertEqual(still_bad.returncode, 1)
            self.assertEqual(still_bad.stdout.strip().splitlines(), ['unrelated 1 requires missing-dependency, which is not installed.'])
            self.assertEqual(setup.receipt(prefix)['status'], 'failed')
            self.assertEqual(setup.receipt(prefix)['clone_packages'], expected)
            self.assertFalse(probes)
            run([py, '-m', 'pip', 'uninstall', '-y', 'unrelated'], check=True, capture_output=True)
            # The same owned receipt must also work under a newly stricter policy.
            # Real pip can use only our local wheels; inherited pip destinations and
            # requirements must not leak into an explicitly offline install.
            offline_args = list(args)
            offline_args[offline_args.index('--package-access') + 1] = 'offline'
            run([py, '-m', 'pip', 'uninstall', '-y', 'torchaudio'], check=True, capture_output=True)
            with patch.dict(os.environ, PIP_REQUIREMENT='/nonexistent/offline-must-ignore-this'):
                setup.main(offline_args)
            self.assertEqual(run(check, capture_output=True).returncode, 0)
            self.assertEqual(setup.receipt(prefix)['status'], 'ready')
            self.assertEqual(setup.receipt(prefix)['spec'], spec)
            self.assertEqual(probes, [expected])
            self.assertEqual(snapshot(), before)
            self.assertEqual(sentinel.read_text(), 'factory')
            cfg = base / 'pip.conf'
            cfg.write_text(f'[install]\ntarget = {vendor}\n')
            with self.assertRaises(CalledProcessError):
                setup.clone_profile(prefix, expected, dict(os.environ, PIP_CONFIG_FILE=str(cfg)))
