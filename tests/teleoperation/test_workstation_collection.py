"""Workstation wizard and its read-only local speaker. Never contact a robot."""
import contextlib
import io
import json
import os
from pathlib import Path
import pty
import pwd
import re
import select
import shlex
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

import collector_pc_speech as events
from scripts import _collection_target as target, start_collection as cli, terminal_speech as audio

ROOT = Path(__file__).resolve().parents[2]


class WizardTest(unittest.TestCase):
    def test_plans_and_safe_arguments(self):
        with contextlib.redirect_stdout(io.StringIO()):
            for mode in target.MODES:
                argv = ['--mode', mode, '--dataset', '共同数据集', '--task', "Don't lose $(date); $HOME",
                        '--set', 'WITH_EEF_ACTION=1']
                if mode == 'subtask':
                    argv += ['--subtasks-json', '["接住", "放下"]']
                base, plan = cli.plan(cli.arguments(argv), dict(defaults={}, output='/data'))
                self.assertEqual(base, '/data/共同数据集')
                self.assertEqual(plan['options'], {'WITH_EEF_ACTION': '1'})
                self.assertEqual(json.loads(shlex.split(cli.remote('start', **plan))[-1]), plan)
        for mode, name, stages, opts in [('vr', '../outside', [], {}), ('keyboard', 'ok', ['stage'], {}),
                ('subtask', 'ok', [], {}), ('dagger', 'ok', [], {'DAGGER_PUBLISH': '1'}),
                ('vr', 'ok', [], {'WITH_UPPER_WAIST': '1', 'WITH_WAIST': '1'})]:
            with self.subTest(mode=mode, name=name, opts=opts), self.assertRaises(ValueError):
                target.validate(mode, name, 'task', stages, opts)

    def test_changed_target_cannot_launch(self):
        with patch.object(target, 'inspect_target', return_value=(ROOT, {}, {'id': '344'})), \
                patch('os.execvp') as execute, self.assertRaisesRegex(ValueError, 'changed'):
            target.main('start', dict(user='ubuntu', target={'id': '300'}))
        execute.assert_not_called()

    def test_stream_identity_order_and_repeated_words(self):
        def packets(*items):
            out = [dict(version=1, session_id='same', seq=i, **item) for i, item in enumerate(items, 1)]
            return io.BytesIO(b''.join(json.dumps(row).encode() + b'\n' for row in out))
        hello = dict(kind='connected', base_dir='/data/one', mode='vr')
        cue = dict(kind='speech', id='first', text='下一步')
        self.assertEqual(list(audio.cues(packets(hello, cue, cue, {**cue, 'id': 'second'}, {'kind': 'ended'}),
                                         '/data/one', 'vr')), ['下一步'] * 2)
        with self.assertRaisesRegex(ValueError, 'source'):
            list(audio.cues(packets(hello, cue), '/data/other', 'vr'))
        with self.assertRaises(EOFError):
            list(audio.cues(packets(hello), '/data/one', 'vr'))
        with self.assertRaisesRegex(ValueError, 'sequence'):
            list(audio.cues(io.BytesIO(packets(hello, cue).getvalue().replace(b'"seq": 2', b'"seq": 4')), '/data/one', 'vr'))

    def test_old_run_with_same_dataset_cannot_be_followed(self):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            log = base / 'logs/1.record_lerobot_official.log'
            log.parent.mkdir()
            log.write_text('historical save')
            proc = base / 'proc/987'
            proc.mkdir(parents=True)
            (proc / 'cmdline').write_bytes(b'python\0record_lerobot_official.py\0--status-file\0' +
                                           os.fsencode(base / '.official_recording_status.json') + b'\0')
            (proc / 'environ').write_bytes(b'COLLECTOR_PC_RUN=' + b'a' * 32 + b'\0')
            (base / '.official_recording_pids').write_text(f'recorder 987 {log}\n')
            with self.assertRaisesRegex(RuntimeError, 'No matching'):
                events.launched_source(base, 'recorder', 'b' * 32, 0, proc=proc.parent)
            with self.assertRaisesRegex(RuntimeError, 'No matching'):
                events.launched_source(base, 'vr', 'a' * 32, 0, proc=proc.parent)

    def test_voice_test_is_local_only(self):
        with patch.object(audio, 'voice', return_value=['fixture']), patch.object(audio, 'speak') as speak, \
                patch.object(cli, 'Connection') as ssh, contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(cli.main(['--test-speech']), 0)
        speak.assert_called_once()
        ssh.assert_not_called()


# Local subprocess transport implements just the OpenSSH command contract. The
# foreground really has a PTY, the observer really uses a pipe and /proc, and
# playback runs on the other side. All executables/data are disposable.
SSH = '''#!/usr/bin/env python3
import os, sys
assert '127.0.0.1' in sys.argv
if '-fNT' in sys.argv or '-O' in sys.argv: sys.exit(0)
assert '-tt' in sys.argv or '-T' in sys.argv
os.environ['FIXTURE_REMOTE'] = '1'
os.execvp('bash', ['bash', '-c', sys.argv[-1]])
'''
VOICE = '''#!/usr/bin/env python3
import os, sys
assert 'FIXTURE_REMOTE' not in os.environ
if '-L' in sys.argv: print('Local Mandarin   cmn   none')
elif os.environ.get('BROKEN_VOICE'): sys.exit(2)
else:
 with open(os.environ['SPOKEN'], 'a') as f: print(sys.argv[-1].strip(), file=f)
'''
LAUNCH = '''import json, os, pathlib, subprocess, sys, time
P = pathlib.Path
assert sys.stdin.isatty() and os.environ.get('ROS_FIXTURE') == 'loaded'
mode=os.environ['COLLECTOR_MODE']; vr=mode in ('vr','subtask')
base=P(os.environ['OUTPUT_BASE_DIR']) / sys.argv[1]; logs=base/'logs'; logs.mkdir(exist_ok=True, parents=True)
rec=logs/'2.record_lerobot_official.log'; hand=logs/'2.vr_control.log'; rec.touch(); hand.touch()
children=[]
def spawn(script, flag, value):
 children.append(subprocess.Popen([sys.executable,script,flag,str(value)],stdin=subprocess.DEVNULL))
 return children[-1].pid
def cue(text, payload):
 with (hand if vr else rec).open('a') as f: print('[VR speech disabled] '+text if vr else payload,file=f)
try:
 pid=spawn('record_lerobot_official.py','--status-file',base/'.official_recording_status.json')
 ids=f'recorder {pid} {rec}\\n'
 if vr: ids+=f'vr_control {spawn("vr_collector_control.py","--base-dir",base)} {hand}\\n'
 (base/'.official_recording_pids').write_text(ids)
 receipt='[COLLECTOR RECEIPT] '
 cue('开始录制',receipt+json.dumps(dict(event='start',success=True)))
 print('FIXTURE_READY', mode, os.environ['ACTION_MODE'], os.environ['TASK_TEXT'], flush=True)
 assert sys.stdin.readline().strip() == 'q'
 cue('后台保存中，可以开始下一条',receipt+json.dumps(dict(event='save_queued',success=True)))
 cue('第1条已保存','[SAVED BACKGROUND] Episode 0 | 42 frames')
finally:
 for p in children: p.terminate(); p.wait()
'''


@unittest.skipIf(os.getuid() == 0, 'robot identity checks require a non-root login')
class StationaryTerminalTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(); self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name)
        root = self.home / 'CB_Autolife_Data_Collector'
        (root / 'scripts').mkdir(parents=True)
        shutil.copy(ROOT / 'scripts/deploy_site.py', root / 'scripts')
        (root / 'scripts/source_ros_env.sh').write_text('export ROS_FIXTURE=loaded\n')
        (root / 'start_lerobot_official_collect.sh').write_text('exec python3 launch.py "$1"\n')
        (root / 'launch.py').write_text(LAUNCH)
        for name in ('record_lerobot_official.py', 'vr_collector_control.py'):
            (root / name).write_text('import time; time.sleep(40)\n')
        (root / 'dagger').mkdir(); (root / 'dagger/session.py').touch()
        subprocess.run(['git', 'init', '-q', str(root)], check=True)
        subprocess.run(['git', '-C', str(root), '-c', 'user.name=fixture', '-c', 'user.email=a@localhost',
                        '-c', 'commit.gpgsign=false', 'commit', '-qm', 'fixture', '--allow-empty'], check=True)
        self.data = self.home / 'data parent'; self.data.mkdir()
        suffix = re.search(r'-(\d+)$', socket.gethostname().split('.')[0])
        site = self.home / '.config/autolife_collector/site.env'; site.parent.mkdir(parents=True)
        site.write_text(f"ROBOT_ID={suffix[1] if suffix else '999'}\nROBOT_TYPE=autolife_s3\nROS_DOMAIN_ID=0\n"
                        f"OUTPUT_BASE_DIR={shlex.quote(str(self.data))}\n")
        self.spoken = self.home / 'spoken'
        self.bin = self.home / 'bin'; self.bin.mkdir()
        for name, content in (('ssh', SSH), ('spd-say', VOICE)):
            p = self.bin / name; p.write_text(content); p.chmod(0o700)

    def exercise(self, mode, *, cancel=False, broken=False):
        master, slave = pty.openpty()
        argv = [sys.executable, '-B', str(ROOT / 'scripts/start_collection.py'),
                '--host', '127.0.0.1', '--user', pwd.getpwuid(os.getuid()).pw_name,
                '--mode', mode, '--dataset', mode, '--task', "opaque $(echo bad); '测试'"]
        if mode == 'subtask': argv += ['--subtasks-json', '["one","two"]']
        env = dict(os.environ, HOME=str(self.home), PATH=f"{self.bin}:{os.environ['PATH']}",
                   SPOKEN=str(self.spoken), PYTHONDONTWRITEBYTECODE='1')
        if broken: env['BROKEN_VOICE']='1'
        proc = subprocess.Popen(argv, env=env, stdin=slave, stdout=slave, stderr=slave, close_fds=True)
        os.close(slave)
        output = bytearray()
        def await_text(text):
            until=time.monotonic()+8
            while text.encode() not in output and time.monotonic()<until:
                if select.select([master], [], [], .1)[0]:
                    try: output.extend(os.read(master, 65536))
                    except OSError: break
            self.assertIn(text, output.decode(errors='replace'))
        try:
            await_text('Start this Collector')
            self.assertFalse((self.data/mode).exists())
            os.write(master, b'\n' if cancel else b'yes\n')
            if cancel:
                await_text('Cancelled')
            else:
                await_text('FIXTURE_READY '+mode+' '+('joint' if mode=='dagger' else 'status_target'))
                if broken: await_text('Workstation speech unavailable')
                else:
                    until=time.monotonic()+5
                    while not self.spoken.exists() and time.monotonic()<until: time.sleep(.03)
                    self.assertTrue(self.spoken.exists(), output.decode(errors='replace'))
                os.write(master, b'q\n')
            self.assertEqual(proc.wait(timeout=8), 0, output.decode(errors='replace'))
        finally:
            if proc.poll() is None: proc.kill(); proc.wait()
            os.close(master)

    def test_all_modes_record_only_after_confirmation_and_speak_on_the_computer(self):
        for mode in target.MODES:
            with self.subTest(mode=mode):
                self.spoken.unlink(missing_ok=True)
                self.exercise(mode)
                self.assertEqual(self.spoken.read_text().splitlines(), ['开始录制', '后台保存中，可以开始下一条', '第1条已保存'])

    def test_cancellation_and_broken_voice_do_not_start_or_stop_the_wrong_session(self):
        self.exercise('vr', cancel=True)
        self.assertFalse((self.data/'vr').exists())
        self.exercise('keyboard', broken=True)
        self.assertTrue((self.data/'keyboard/logs/2.record_lerobot_official.log').is_file())
