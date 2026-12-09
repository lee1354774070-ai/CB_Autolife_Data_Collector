#!/usr/bin/env python3
"""Create and verify an isolated Collector environment, without hardware control.

Requires an existing Conda installation and ROS 2 Jazzy on Linux x86_64. The
installer never changes drivers, system packages, services or an existing
unmanaged environment. --check only imports dependencies, probes JPEG decode
and round-trips a tiny synthetic dataset in a temporary directory.
"""
from __future__ import annotations

import argparse
import fcntl
import json
import os
from pathlib import Path
import platform
import re
import shlex
import shutil
import subprocess
import sys
import tempfile

if __package__:
    from . import conda_download, torch_download
    from ._clone_packages import BASE_ARROW
    from .deploy_env_state import PROTECTED, can_resume, marker_for, package_access, prefix_id, private_python, receipt
    from .deploy_gpu import CUDA_WHEEL, GPU_SPACE_GIB, TORCH, VISION, device
else:
    import conda_download
    import torch_download
    from _clone_packages import BASE_ARROW
    from deploy_env_state import PROTECTED, can_resume, marker_for, package_access, prefix_id, private_python, receipt
    from deploy_gpu import CUDA_WHEEL, GPU_SPACE_GIB, TORCH, VISION, device

ROOT = Path(__file__).resolve().parents[1]
PACKAGES = (
    'lerobot==0.6.0', 'datasets==4.8.5', f'pyarrow=={BASE_ARROW}', 'av==15.1.0',
    'numpy==2.2.6', 'opencv-python-headless==4.13.0.92',
)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--name', default='collector', help='New Conda environment name (default: collector).')
    parser.add_argument('--backend', choices=('auto', 'cpu', 'nvjpeg'), default='auto',
                        help='auto detects NVIDIA hardware; nvjpeg requires it; cpu installs CPU torch.')
    parser.add_argument('--clone', help='Optional existing Conda environment name or absolute prefix to clone; never modified.')
    parser.add_argument('--conda', type=Path, help='Conda executable; otherwise use CONDA_EXE, PATH or common home installations.')
    parser.add_argument('--ros-setup', type=Path, default=Path('/opt/ros/jazzy/setup.bash'),
                        help='Existing Jazzy setup.bash; ROS and drivers are not installed.')
    parser.add_argument('--package-access', choices=('site', 'offline'),
                        help='site authorizes missing packages from configured sources; offline permits local packages only. '
                             'Default: ask before downloads. An offline Conda policy always wins.')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--resume', action='store_true', help='Resume only an incomplete install owned by this script, with the same options.')
    mode.add_argument('--check', action='store_true', help='Check an existing environment without installing or configuring packages.')
    mode.add_argument('--dry-run', action='store_true', help='Print the installation plan without writing files or installing packages.')
    parser.add_argument('--_probe', choices=('cpu', 'nvjpeg'), help=argparse.SUPPRESS)
    parser.add_argument('--_expected', type=json.loads, help=argparse.SUPPRESS)
    parser.add_argument('--recovery-for', help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]*', args.name):
        parser.error('--name must be a simple environment name, not a path')
    if args.name in PROTECTED and not args.check:
        parser.error('Use a new environment name; factory and base environments are protected')
    return args


def conda_executable(explicit=None):
    candidates = ([explicit] if explicit else [os.environ.get('CONDA_EXE'), shutil.which('conda'),
                  Path.home() / 'miniconda3/bin/conda', Path.home() / 'anaconda3/bin/conda'])
    for value in candidates:
        if value and Path(value).is_file() and os.access(value, os.X_OK):
            return Path(value).resolve()
    raise RuntimeError('Conda was not found. Install Miniconda first or pass --conda /path/bin/conda.')


def choose_backend(requested):
    return 'nvjpeg' if device(requested) else 'cpu'


class CloneCacheMiss(RuntimeError):
    """Conda itself reported that the offline clone needs a remote artifact."""


CACHE_ERROR = re.compile(r'^\s*(?:OfflineError|SpecNotFoundInPackageCache)\s*:|'
                         r'^\s*EnforceUnusedAdapter called with url\b|'
                         r'^\s*"exception_name"\s*:\s*"(?:OfflineError|SpecNotFoundInPackageCache)"\s*,?\s*$')
CACHE_DETAIL = 'This command is using a remote connection in offline mode.'
ANSI_CSI = re.compile(r'\x1b\[[0-?]*[ -/]*[@-~]')
OTHER_ERROR = re.compile(r'^\s*(?!CondaMultiError:)(?:[\w.]+(?:Error|Exception)|ERROR)\s*:|'
                         r'\b(?:Permission denied|No space left on device|Read-only file system)\b', re.I)


def run(command, *, env=None, diagnose_clone=False):
    if 'collector-env-check' in command:
        message = 'Checking ROS imports, JPEG decode and LeRobot data round trip ...'
    elif '--require-hashes' in command:
        message = 'Installing verified Torch wheels from the private local wheelhouse ...'
    else:
        message = '+ ' + shlex.join(map(str, command))
    print(message, flush=True)
    if diagnose_clone:
        # Conda repeats the same offline diagnostic per package (sometimes twice).
        # Only collapse that diagnostic. A coexisting failure must remain fatal.
        with subprocess.Popen(list(map(str, command)), env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              text=True, errors='replace') as proc:
            miss = other_failure = cache_block = False
            for line in proc.stdout:
                plain = ANSI_CSI.sub('', line).strip()
                if CACHE_ERROR.search(plain):
                    miss = cache_block = True
                    continue
                if (miss and plain == CACHE_DETAIL) or (cache_block and not plain):
                    continue
                cache_block = False
                other_failure |= bool(OTHER_ERROR.search(plain))
                print(line, end='', flush=True)
            if code := proc.wait():
                if miss and not other_failure:
                    raise CloneCacheMiss('Conda clone cache is incomplete.')
                raise subprocess.CalledProcessError(code, command)
        return
    return subprocess.run(list(map(str, command)), check=True, env=env)


def confirm_package_access(conda, requested, preview):
    policy = package_access(conda)
    if policy == 'offline' or requested == 'offline':
        return 'offline'
    if requested == 'site' or preview:
        return 'site'
    if not sys.stdin.isatty():
        raise RuntimeError('Package downloads require confirmation: use --package-access site or offline.')
    try:
        reply = input('Use cached packages and download missing ones (public conda-forge and Torch may use mirrors)? '
                      '[download/offline, Enter cancels]: ').strip().lower()
    except EOFError:
        reply = ''
    if reply not in ('download', 'offline'):
        raise RuntimeError('Cancelled before installing packages.')
    return 'site' if reply == 'download' else 'offline'


def create_environment(command, prefix):
    # One attempt. Conda already reuses its package cache in normal clone mode.
    # Preserve any untracked SDK files copied before a genuine failure.
    prefix.mkdir(mode=0o700)
    owned = prefix_id(prefix)
    try:
        run(conda_download.for_create(command, prefix.parent.parent), diagnose_clone='--offline' in command)
        if prefix_id(prefix) != owned or not private_python(prefix):
            raise RuntimeError('Conda did not create the expected Python environment.')
        return owned
    except Exception as exc:
        if os.path.lexists(prefix):
            if prefix_id(prefix) != owned:
                raise RuntimeError('Target changed during creation; left untouched.') from exc
            if any(prefix.iterdir()):
                saved = Path(tempfile.mkdtemp(prefix=f'.collector-incomplete-{prefix.name}-', dir=prefix.parent)) / 'prefix'
                prefix.rename(saved)
                print(f'Partial environment preserved: {saved}', flush=True)
            else:
                prefix.rmdir()
        if isinstance(exc, CloneCacheMiss):
            raise RuntimeError('Offline cache incomplete. Supply the missing Conda packages locally and rerun; '
                               'no download attempted.') from None
        raise


def atomic_json(path, payload):
    # Keep install ownership even after interruption, without a partial JSON.
    fd, temporary = tempfile.mkstemp(prefix=path.name + '.', dir=path.parent)
    try:
        with os.fdopen(fd, 'w') as stream:
            json.dump(payload, stream, indent=2)
            stream.write('\n')
        os.replace(temporary, path)
    finally:
        Path(temporary).unlink(missing_ok=True)


def install_commands(conda, prefix, backend, source, *, profile=None, offline=False):
    flavor = CUDA_WHEEL if backend == 'nvjpeg' else 'cpu'
    torch_pins = [f'torch=={TORCH}+{flavor}', f'torchvision=={VISION}+{flavor}']
    create = [conda, 'create', '-y', '-p', prefix]
    create += ['--clone', source] if source else ['python=3.12', 'pip', '--no-default-packages']
    pip = [prefix / 'bin/python', '-m', 'pip', 'install', '--no-cache-dir', '--disable-pip-version-check']
    packages = list(PACKAGES)
    if profile is not None:
        if profile['torchaudio']:
            torch_pins.append(f'torchaudio=={TORCH}+{flavor}')
        packages[packages.index(f'pyarrow=={BASE_ARROW}')] = 'pyarrow==' + profile['pyarrow']
        if profile['streamlit'] is not None:
            packages.append('streamlit==' + profile['streamlit'])
        # Run pip in the verified target, ignoring user-site imports and keeping
        # the existing package mirrors. The original request spec stays unchanged.
        pip[1:1] = ['-I', '-B']
        pip += ['--no-user', '--prefix', prefix]
    index = ['--index-url', f'https://download.pytorch.org/whl/{flavor}']
    if offline:
        create.append('--offline')
        # No indexes, sdists, dependency URLs, or user pip configuration. Only
        # already installed wheels or explicitly supplied local wheels are eligible.
        pip += ['--no-index', '--no-deps', '--only-binary=:all:']
        wanted = {tuple(pin.lower().replace('-', '_').split('==')) for pin in (*packages, *torch_pins)}
        for directory in shlex.split(os.environ.get('PIP_FIND_LINKS', '')):
            if not Path(directory).is_absolute() or not Path(directory).is_dir():
                raise ValueError('Offline PIP_FIND_LINKS accepts only existing absolute local wheel directories.')
            # Passing the directory itself would also make its HTML indexes
            # eligible. Advertise only reviewed package/version pairs as files.
            for file in sorted(Path(directory).glob('*.whl')):
                if tuple(file.name.lower().split('-', 2)[:2]) in wanted and file.is_file():
                    pip += ['--find-links', str(file)]
        index = []
    return [create,
            pip + torch_pins + index,
            pip + packages + torch_pins]


def clone_profile(prefix, saved, env):
    helper = Path(__file__).with_name('_clone_packages.py')
    return json.loads(subprocess.check_output(
        [prefix / 'bin/python', '-I', '-B', helper, prefix, json.dumps(saved)], env=env, text=True))


def check_environment(prefix, backend, ros_setup, *, profile=None):
    env = os.environ.copy()
    for name in ('PYTHONHOME', 'PYTHONPATH', 'CYCLONEDDS_URI'):
        env.pop(name, None)
    env.update(PYTHONDONTWRITEBYTECODE='1', HF_HUB_OFFLINE='1', HF_DATASETS_OFFLINE='1',
               ROS_DOMAIN_ID='211', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
    run([prefix / 'bin/python', '-I', '-B', '-m', 'pip', 'check'], env=env)
    # Source ROS only inside this subprocess; no rclpy.init, subscriptions,
    # publishers or SHM reads are performed by the probe.
    run(['bash', '-c', 'set -e\nset +u\nsource "$1"\n'
         'export LD_LIBRARY_PATH="$2/lib:${LD_LIBRARY_PATH:-}"\n'
         'py="$2/bin/python"; shift 2; exec "$py" -B -s "$@"',
         'collector-env-check', ros_setup, prefix, Path(__file__).resolve(), '--_probe', backend,
         *(['--_expected', json.dumps(profile)] if profile is not None else [])], env=env)


def probe(backend, expected=None):
    from importlib import import_module
    from importlib.metadata import version
    import logging
    import av
    import numpy as np
    import pyarrow.parquet as pq
    import torch
    sys.path.insert(0, str(ROOT))
    import record_lerobot_official as recorder  # Imports ROS and the real recorder dependencies; no node created.
    from collector.sensors.jpeg_decoding import select_jpeg_decoder
    av.logging.set_libav_level(av.logging.ERROR)  # Only this synthetic probe; suppress per-frame x264 statistics.
    if sys.version_info[:2] != (3, 12):
        raise RuntimeError('ROS 2 Jazzy requires this installer to use Python 3.12')
    if expected is not None:
        flavor = CUDA_WHEEL if backend == 'nvjpeg' else 'cpu'
        expected_versions = {'pyarrow': expected['pyarrow'], 'torch': f'{TORCH}+{flavor}', 'torchvision': f'{VISION}+{flavor}'}
        if expected['streamlit'] is not None:
            expected_versions['streamlit'] = expected['streamlit']
        if expected['torchaudio']:
            import_module('torchaudio')  # Verify the native ABI, not just the wheel metadata.
            expected_versions['torchaudio'] = f'{TORCH}+{flavor}'
        installed = {name: version(name) for name in expected_versions}
        if installed != expected_versions:
            raise RuntimeError(f'Clone package mismatch: {installed}; expected {expected_versions}')
    logging.basicConfig(level=logging.INFO)
    decoder = select_jpeg_decoder('nvjpeg' if backend == 'nvjpeg' else 'opencv',
                                  'cuda:0', logging.getLogger('collector-setup'))
    features = {
        'observation.state': {'dtype': 'float32', 'shape': (1,), 'names': ['joint']},
        'action': {'dtype': 'float32', 'shape': (1,), 'names': ['joint']},
        'observation.images.probe': {'dtype': 'video', 'shape': (32, 32, 3),
                                     'names': ['height', 'width', 'channels']},
    }
    with tempfile.TemporaryDirectory(prefix='collector-install-probe-') as temporary:
        root = Path(temporary) / 'dataset'
        dataset = recorder.LeRobotDataset.create('local/install_probe', fps=30, root=root, features=features,
                         rgb_encoder=recorder.RGBEncoderConfig(vcodec='h264'), image_writer_threads=0)
        try:
            for i in range(3):
                dataset.add_frame({'observation.state': np.array([i], dtype=np.float32),
                                   'action': np.array([i], dtype=np.float32),
                                   'observation.images.probe': np.full((32, 32, 3), 60 + i, dtype=np.uint8),
                                   'task': 'Synthetic installation probe, not training data'})
            dataset.save_episode(parallel_encoding=False)
        finally:
            dataset.finalize()
        rows = sum(pq.read_metadata(p).num_rows for p in (root / 'data').rglob('*.parquet'))
        paths = list((root / 'videos').rglob('*.mp4'))
        if rows != 3 or len(paths) != 1:
            raise RuntimeError('LeRobot dataset probe produced incomplete metadata/video')
        with av.open(str(paths[0])) as container:
            if sum(1 for _ in container.decode(video=0)) != 3:
                raise RuntimeError('Encoded probe video did not decode to three frames')
    print(f"Verified: ROS imports, {'nvJPEG' if decoder else 'OpenCV'} decoder, "
          f"3 Parquet rows and 3 decoded video frames (torch {torch.__version__}).")


def main(argv=None):
    args = parse_args(argv)
    os.environ.update(LC_ALL='C.UTF-8', LANGUAGE='en')
    if args._probe:
        probe(args._probe, args._expected)
        return
    if platform.system() != 'Linux' or platform.machine() not in ('x86_64', 'AMD64'):
        raise RuntimeError('This installer targets Linux x86_64 robots, not Jetson/Thor or other platforms.')
    if not args.ros_setup.is_file():
        raise RuntimeError(f'ROS setup not found: {args.ros_setup}. Install ROS 2 Jazzy separately.')
    conda = conda_executable(args.conda)
    base = Path(subprocess.check_output([str(conda), 'info', '--base'], text=True).strip()).resolve()
    prefix = base / 'envs' / args.name
    if prefix.is_symlink():
        raise RuntimeError('Refusing a symlink environment prefix')
    backend = choose_backend(args.backend)
    if args.check:
        if not (prefix / 'bin/python').is_file():
            raise RuntimeError(f'Environment not found: {prefix}')
        check_environment(prefix, backend, args.ros_setup)
        return
    source = None
    if args.clone:
        if not Path(args.clone).is_absolute() and not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]*', args.clone):
            raise RuntimeError('--clone must be an environment name or absolute prefix')
        source = (Path(args.clone) if Path(args.clone).is_absolute() else base / 'envs' / args.clone).resolve()
        if source == prefix or not (source / 'bin/python').is_file():
            raise RuntimeError('Clone source must be an existing, different environment')
        version = subprocess.check_output([str(source / 'bin/python'), '-I', '-B', '-c',
                   'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")'], text=True).strip()
        if version != '3.12':
            raise RuntimeError('Clone source must use Python 3.12 for ROS 2 Jazzy; use a fresh install instead.')
    # Bind ownership to the request, not to transient cache or network access.
    commands = install_commands(conda, prefix, backend, source)
    marker = marker_for(prefix)
    spec = dict(version=2, prefix=str(prefix), backend=backend, clone=str(source) if source else None,
                ros_setup=str(args.ros_setup.resolve()),
                commands=[[str(value) for value in command] for command in commands])
    access = confirm_package_access(conda, args.package_access, args.dry_run)
    print('Package access: ' + ('OFFLINE (local packages only).' if access == 'offline' else
                               'SITE (fresh public conda-forge: upstream/Tsinghua; missing Torch wheels: official/NJU).'), flush=True)
    commands = install_commands(conda, prefix, backend, source, offline=access == 'offline')
    if args.dry_run:
        if prefix.exists() or marker.exists():
            raise RuntimeError('Target exists; choose another --name or use --check')
        print(f'Plan only: environment={prefix}, backend={backend}, clone={source or "-"}.')
        if not source and access == 'site':
            print('Conda step: compare routes only for standard public conda-forge, after confirmation. No probe in preview.')
        for i, command in enumerate(commands):
            if i == 1 and access == 'site':
                print('Torch step: check installed versions; choose official or NJU for missing wheels after confirmation. No probe in preview.')
            else:
                print(shlex.join(map(str, command)))
        if source:
            print('Inherited wheels are checked after clone creation.')
        print('Then: pip check, isolated synthetic probe, configure LEROBOT_PY for this environment only.')
        return
    required_gb = GPU_SPACE_GIB if backend == 'nvjpeg' else 6
    free = shutil.disk_usage(prefix.parent if prefix.parent.exists() else base).free
    if free < required_gb * 1024 ** 3:
        raise RuntimeError(f'At least {required_gb} GiB free is required before installation; '
                           f'available: {free / 1024 ** 3:.1f} GiB. No packages were changed.')
    prefix.parent.mkdir(parents=True, exist_ok=True)
    lock_path = marker.with_suffix('.lock')
    with os.fdopen(os.open(lock_path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600), 'w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(f'Another installer is using {prefix}') from exc
        record = receipt(prefix)
        if args.resume:
            # Accept only the exact legacy manifest, including its historical
            # unconditional --offline clone. Never run that manifest verbatim.
            if record and record['spec'].get('version') == 1:
                legacy = dict(spec, version=1, commands=[list(c) for c in spec['commands']])
                if source:
                    legacy['commands'][0].append('--offline')
                if record['spec'] == legacy:
                    spec = legacy
            if (not record or record.get('spec') != spec or record['status'] == 'ready' or
                    record.get('recovery_for') != args.recovery_for or not can_resume(prefix, record)):
                raise RuntimeError('--resume requires an incomplete install owned by this script with identical options')
        elif os.path.lexists(prefix) or record:
            raise RuntimeError('Target exists; it will not be changed. Choose another --name or use --check.')
        state = dict(spec=spec, status='installing', stage='create', recovery_for=args.recovery_for)
        if args.resume and record.get('stage') == 'packages':
            state.update(stage='packages', prefix_id=record['prefix_id'])
            if 'clone_packages' in record:
                state['clone_packages'] = record['clone_packages']
        atomic_json(marker, state)
        try:
            if state['stage'] == 'create':
                owned = create_environment(commands[0], prefix)
                state.update(stage='packages', prefix_id=owned)
                atomic_json(marker, state)
            env = {k: v for k, v in os.environ.items() if k not in
                   ('PYTHONHOME', 'PYTHONPATH', 'PYTHONUSERBASE', 'PIP_TARGET', 'PIP_PREFIX', 'PIP_ROOT', 'PIP_USER')}
            if access == 'offline':
                env = {k: v for k, v in env.items() if not k.startswith('PIP_')}
                env.update(PIP_CONFIG_FILE=os.devnull, PIP_NO_INDEX='1', PIP_DISABLE_PIP_VERSION_CHECK='1')
            profile = None
            if source is not None:
                profile = clone_profile(prefix, state.get('clone_packages'), env)
                commands = install_commands(conda, prefix, backend, source, profile=profile, offline=access == 'offline')
                state['clone_packages'] = profile
                atomic_json(marker, state)
                audio = f"{TORCH}+{CUDA_WHEEL if backend == 'nvjpeg' else 'cpu'}" if profile['torchaudio'] else '-'
                print(f"Clone packages: PyArrow={profile['pyarrow']}, "
                      f"TorchAudio={audio}, Streamlit={profile['streamlit'] or '-'}", flush=True)
            # Select routes only after consent, inside the owned environment.
            # Neither the real-time network choice nor temporary wheel paths
            # belong in the receipt used to recognize previous installs.
            flavor = CUDA_WHEEL if backend == 'nvjpeg' else 'cpu'
            if access == 'offline':
                run(commands[1], env=env)
            else:
                torch_download.install(prefix, commands[1], flavor, env, run)
            run(commands[2], env=env)
            check_environment(prefix, backend, args.ros_setup, profile=profile)
            run([conda, 'env', 'config', 'vars', 'set', '-p', prefix, f'LEROBOT_PY={prefix}/bin/python'])
            atomic_json(marker, dict(state, status='ready'))
        except BaseException:
            atomic_json(marker, dict(state, status='failed'))
            raise
    print(f'Environment ready: {prefix}\nActivate with: conda activate {args.name}\n'
          f'Or set: LEROBOT_PY={prefix}/bin/python\n'
          'No recorder, robot control or hardware service was started.')


if __name__ == '__main__':
    try:
        main()
    except subprocess.CalledProcessError as exc:
        sys.exit(exc.returncode or 1)  # Conda/pip/the probe already printed the underlying cause.
    except (ImportError, RuntimeError, OSError, ValueError, subprocess.SubprocessError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        sys.exit(1)
