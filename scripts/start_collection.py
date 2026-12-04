#!/usr/bin/env python3
"""Start an installed robot Collector from one workstation terminal, with local Chinese speech."""
import argparse
from contextlib import nullcontext
import json
from pathlib import Path
import secrets
import shlex
import shutil
import subprocess
import sys
import tempfile

if __package__:
    from . import _collection_target as target, terminal_speech as audio
    from .deploy_collector import Connection, ask, checked, choice, endpoint
else:
    import _collection_target as target
    import terminal_speech as audio
    from deploy_collector import Connection, ask, checked, choice, endpoint


def remote(phase, **request):
    # Passing the small helper in the command leaves stdin entirely for the
    # operator. No extra robot-side package or new launcher installation.
    return shlex.join(['python3', '-IB', '-c', Path(target.__file__).read_text(), phase, json.dumps(request)])


def arguments(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--host', help='Robot IP; prompted when omitted (default login ubuntu, port 22)')
    p.add_argument('--user', help='SSH login')
    p.add_argument('--port', help='SSH port')
    p.add_argument('--identity', type=Path, default=Path('~/.ssh/id_ed25519'), help='Workstation SSH key path')
    p.add_argument('--mode', choices=target.MODES)
    p.add_argument('--dataset', help='One dataset directory name; same name and schema resume on the robot')
    p.add_argument('--task', help='Task instruction stored in each episode')
    p.add_argument('--subtasks-json', help='Ordered JSON list; otherwise enter one stage per line for subtask mode')
    p.add_argument('--set', dest='settings', action='append', metavar='NAME=VALUE', default=[],
                   help='Repeat to override a site/default setting: ' + ', '.join(target.OPTIONS))
    group = p.add_mutually_exclusive_group()
    group.add_argument('--mute', action='store_true', help='No workstation audio; robot VR_SPEECH is independent')
    group.add_argument('--test-speech', action='store_true', help='Speak a test phrase locally and exit; no SSH or collection')
    return p.parse_args(argv)


def plan(args, site):
    mode = args.mode or choice('Collection mode', target.MODES, 'keyboard')
    dataset = args.dataset or ask('Dataset directory name on the robot')
    task = args.task or ask('Task instruction', dataset.replace('_', ' '))
    stages = []
    if args.subtasks_json is not None:
        stages = json.loads(args.subtasks_json)
    elif mode == 'subtask':
        print('Enter the ordered stages, one per line. Leave a line empty to finish.')
        while stage := input(f'Subtask {len(stages) + 1}: ').strip():
            stages.append(stage)
    settings = {}
    for item in args.settings:
        key, equals, value = item.partition('=')
        if not equals or key in settings:
            raise ValueError(f'Expected one NAME=VALUE per override, without duplicates: {item!r}')
        settings[key] = value
    effective = {**site['defaults'], **settings}
    target.validate(mode, dataset, task, stages, effective)
    base = str(Path(site['output']) / dataset)
    print(f'\nMode: {mode}   Action source: {"joint" if mode == "dagger" else "status_target"}'
          f'\nDataset: {base}/dataset (existing compatible data resumes)\nTask: {task}')
    if stages:
        print('Subtasks:', ' -> '.join(stages))
    extras = [k.removeprefix('WITH_').lower() for k in target.FLAGS if k.startswith('WITH_') and effective.get(k) == '1']
    print(f"RGB x3   FPS: {effective.get('COLLECT_FPS', '30')}   Extra features: {', '.join(extras) or 'none'}")
    if effective:
        print('Site settings / overrides:', ' '.join(f'{k}={v}' for k, v in effective.items()))
    if mode == 'dagger':
        print('DAgger starts recording when ready. The resident gateway must already be running; this wizard does not start or arm it.')
    else:
        print('Recorder waits for Enter or, in a VR mode, GL+GR+A. Connecting does not start an episode.')
    return base, dict(mode=mode, dataset=dataset, task=task, stages=stages, options=settings)


def collect(conn, args):
    info = json.loads(checked([*conn.session(), '-T', conn.host, remote('inspect', user=conn.user)], capture=True))
    print(f"\nConnected: {info['user']}@{info['host']} ({conn.host}:{conn.port})   Robot ID: {info['id']}"
          f"   Chassis: {info['model']}   ROS domain: {info['domain']}\nCollector: {info['revision'][:12]}   Data parent: {info['output']}")
    base, options = plan(args, info)
    command = None
    if not args.mute:
        try:
            command = audio.voice()
        except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
            audio.warn(exc)
    print('Workstation voice:', command[0] if command else 'off')
    if choice('Start this Collector on the displayed robot?', ('yes', 'no'), 'no') != 'yes':
        print('Cancelled; no recorder started.')
        return 0
    launch_id = secrets.token_hex(16)
    start = remote('start', user=conn.user, target=info, launch_id=launch_id, **options)
    watcher = (audio.feedback(conn, base, options['mode'], launch_id, command) if command else nullcontext())
    with watcher:
        result = subprocess.run([*conn.session(), '-tt', conn.host, start])
    if result.returncode:
        print(f'Collector/SSH exited with {result.returncode}. Check the original session logs; '
              'no automatic restart or save is assumed.', file=sys.stderr)
    return result.returncode


def main(argv=None):
    args = arguments(argv)
    if args.test_speech:
        audio.speak(audio.voice(), '电脑语音播报测试')
        print('Local playback request completed. Confirm you heard the test phrase. No robot was contacted.')
        return 0
    if not sys.stdin.isatty() or not shutil.which('ssh'):
        raise ValueError('Use an interactive workstation terminal with OpenSSH.')
    host, user, port = endpoint(args.host or ask("Enter your robot's IP address"), args.user, args.port)
    with tempfile.TemporaryDirectory(prefix='cb-collect-', dir='/tmp') as tmp:
        conn = Connection(host, user, port, args.identity.expanduser().absolute(), Path(tmp) / 'ssh')
        with conn.login():
            return collect(conn, args)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (EOFError, KeyboardInterrupt):
        sys.exit('Terminal interrupted. If collection had started, verify its final status before restarting.')
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as exc:
        sys.exit(f'Collector terminal: {exc}')
