"""Exercise the installer/upgrade contract with disposable homes and real Git. No robot/network."""
from contextlib import contextmanager, redirect_stdout
import fcntl
import hashlib
import io
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from scripts import _deploy_target as target
from scripts import deploy_collector as wizard


def command(*args, cwd=None):
    return subprocess.check_output(args, cwd=cwd, text=True, stderr=subprocess.PIPE).strip()


INSTALLER = """
from pathlib import Path
import sys
args = sys.argv
home = Path.home()
if (home/'fail-probe').exists(): raise SystemExit(19)
name = args[args.index('--name')+1]
py = home/'conda'/'envs'/name/'bin/python'
action = 'check' if '--check' in args else 'create'
if action == 'create':
    py.parent.mkdir(parents=True)
    py.symlink_to(sys.executable)
assert py.is_file()
with (home/'test-probe-calls').open('a') as out: print(action, file=out)
"""


class ReleaseTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.home = self.root / "robot home"
        self.src = self.root / 'source'
        self.data = self.home / 'data mount'
        self.dest = self.home / target.REPO
        self.config = self.home / target.SETTINGS
        self.data.mkdir(parents=True)
        self.good_data = self.data / 'an existing dataset'
        self.good_data.write_bytes(b'never touch recorded data')
        (self.src / 'scripts').mkdir(parents=True)
        (self.src / 'scripts/setup_collector_env.py').write_text(INSTALLER)
        (self.src / 'start_lerobot_official_collect.sh').write_text('test "$1" = --help\n')
        (self.home / 'conda/bin').mkdir(parents=True)
        self.conda = self.home / 'conda/bin/conda'
        self.conda.write_text('#!/bin/sh\nprintf "%s\\n" "$HOME/conda"\n')
        self.conda.chmod(0o700)
        env = patch.dict(os.environ, HOME=str(self.home), GIT_CONFIG_GLOBAL=os.devnull,
                         GIT_CONFIG_NOSYSTEM='1', GIT_OPTIONAL_LOCKS='0', PYTHONDONTWRITEBYTECODE='1')
        env.start(); self.addCleanup(env.stop)
        self.mock = []
        for p in (patch.object(target, 'ROS', self.conda), patch.object(target, 'ALSHM', self.home/'no-camera'),
                  patch.object(target.socket, 'gethostname', return_value='autolife-robot-999'),
                  patch.object(target.pwd, 'getpwuid'), patch.object(target.os, 'getuid', return_value=1000)):
            self.mock.append(p.start()); self.addCleanup(p.stop)
        self.mock[3].return_value.pw_name = 'demo'
        proc = patch.object(target,'PROC',self.root/'proc')
        proc.start(); self.addCleanup(proc.stop)
        command('git', 'init', '-q', '-b', 'main', self.src)
        self.sha = self.commit('first')
        self.req = dict(mode='install', robot_id='999', user='demo', conda=str(self.conda), sha=self.sha,
                        data=str(self.data), model='s3', domain='0', camera='auto', env_name='collector',
                        backend='cpu', helper='', clone='')

    def commit(self, label):
        (self.src / 'revision.txt').write_text(label)
        command('git', '-C', self.src, 'add', '.')
        command('git', '-C', self.src, '-c', 'user.email=offline@test.invalid', '-c', 'user.name=Offline',
                'commit', '-qm', label)
        return command('git', '-C', self.src, 'rev-parse', 'HEAD')

    def bundle(self):
        with tempfile.TemporaryDirectory(dir=self.root) as tmp:
            file = Path(tmp) / 'release.bundle'
            command('git', '-C', self.src, 'bundle', 'create', file, 'HEAD')
            return io.BytesIO(file.read_bytes())

    def apply(self, req=None):
        req = req or self.req
        with redirect_stdout(io.StringIO()):
            target.apply_release(req, target.plan(req), self.bundle())

    def test_install_upgrade_preserve_local_site_then_verify_pinned_rerun(self):
        self.apply()
        self.assertEqual(command('git','-C',self.dest,'rev-parse','HEAD'), self.sha)
        self.assertEqual(command('git','-C',self.dest,'remote','get-url','origin'), target.ORIGIN)
        with self.config.open('a') as site:
            site.write('# operator settings\nexport EXTRA_SITE_SETTING=retained\n')
        keep = self.config.read_bytes()
        # The manual deployment guide also supports pinned (detached) installations.
        command('git', '-C', self.dest, 'switch','--detach',self.sha)
        newer = self.commit('next')
        req = dict(self.req, mode='upgrade', sha=newer)
        self.apply(req); self.apply(req)
        self.assertEqual(command('git','-C',self.dest,'rev-parse','HEAD'), newer)
        self.assertEqual(command('git','-C',self.dest,'branch','--show-current'), '')
        self.assertEqual(command('git','-C',self.dest,'rev-parse','refs/collector/rollback/'+self.sha), self.sha)
        self.assertEqual(self.config.read_bytes(), keep)
        self.assertEqual((self.home/'test-probe-calls').read_text().splitlines(), ['create','check','check'])
        self.assertEqual(self.good_data.read_bytes(), b'never touch recorded data')
        self.assertEqual(list(self.home.glob('.collector-deploy-*')), [])

    def test_probe_failure_never_activates_or_replaces_site_data(self):
        (self.home/'fail-probe').touch()
        with self.assertRaises(subprocess.CalledProcessError):
            self.apply()
        self.assertFalse(self.dest.exists()); self.assertFalse(self.config.exists())
        (self.home/'fail-probe').unlink()
        self.apply()
        old = self.config.read_bytes()
        newer = self.commit('new')
        (self.home/'fail-probe').touch()
        with self.assertRaises(subprocess.CalledProcessError):
            self.apply(dict(self.req, mode='upgrade', sha=newer))
        self.assertEqual(target.checkout(self.dest)['sha'], self.sha)
        self.assertEqual(self.config.read_bytes(), old)

    def test_install_vs_upgrade_conflicts_and_provenance(self):
        with self.assertRaisesRegex(ValueError,'Nothing installed'):
            target.plan(dict(self.req,mode='upgrade'))
        with self.assertRaisesRegex(ValueError,'Hostname'):
            target.plan(dict(self.req,robot_id='123'))
        self.apply()
        newer = self.commit('next')
        with self.assertRaisesRegex(ValueError,'Select upgrade'):
            target.plan(dict(self.req,sha=newer))
        with self.assertRaisesRegex(ValueError,'site.env differs'):
            target.plan(dict(self.req,mode='upgrade',model='s2'))
        req = dict(self.req,mode='upgrade',sha=newer)
        with patch.object(target, 'qualify') as check, self.assertRaisesRegex(ValueError,'Bundle HEAD'):
            command('git','-C',self.src,'switch','--detach',self.sha)
            self.apply(req)
        check.assert_not_called()
        alt = self.commit('diverged local')
        command('git','-C',self.src,'switch','main'); self.apply(req)
        command('git','-C',self.src,'switch','--detach',alt)
        with patch.object(target,'qualify') as check, self.assertRaises(subprocess.CalledProcessError):
            self.apply(dict(req,sha=alt))
        check.assert_not_called(); self.assertEqual(target.checkout(self.dest)['sha'],newer)

    def test_dirty_busy_incomplete_mount_and_source_require_review(self):
        self.apply()
        req = dict(self.req, mode='upgrade')
        (self.dest/'operator.txt').touch()
        with self.assertRaisesRegex(ValueError,'dirty'):
            target.plan(req)
        (self.dest/'operator.txt').unlink()
        with self.assertRaisesRegex(ValueError,'already exist'):
            target.plan(dict(req,data=str(self.home/'absent')))
        with self.assertRaisesRegex(ValueError,'inside the checkout'):
            target.plan(dict(req,data=str(self.dest)))
        with self.assertRaisesRegex(ValueError,'unprotected name'):
            target.plan(dict(req,env_name='absent'))
        (self.data/'session').mkdir()
        with (self.data/'session/.official_session.lock').open('w') as locked:
            fcntl.flock(locked,fcntl.LOCK_EX)
            with self.assertRaisesRegex(ValueError,'lock is busy'):
                target.plan(req)
        command('git','-C',self.dest,'switch','-c','colleague')
        with self.assertRaisesRegex(ValueError,'branch'):
            target.plan(req)

    def test_target_changes_between_plan_validation_and_activation(self):
        self.apply()
        req = dict(self.req, mode='upgrade', sha=self.commit('not published'))
        approved = target.plan(req)
        with self.config.open('a') as site: site.write('# keep operator changes\n')
        with self.assertRaisesRegex(ValueError, 'changed since confirmation'):
            target.apply_release(req, approved, self.bundle())
        with patch.object(target, 'qualify', side_effect=lambda *_: (self.dest/'new-file').touch()):
            with self.assertRaisesRegex(ValueError, 'dirty'):
                self.apply(req)
        self.assertEqual(command('git','-C',self.dest,'rev-parse','HEAD'), self.sha)
        self.assertTrue((self.dest/'new-file').is_file())

    def test_background_worker_blocks_deployment_without_any_dataset_lock(self):
        pid = target.PROC/'12345'
        pid.mkdir(parents=True)
        (pid/'cmdline').write_bytes(b'/usr/bin/python3\0/old/path/background_saves.py\0--watch\0')
        with self.assertRaisesRegex(ValueError, '12345'):
            target.plan(self.req)
        self.assertFalse(self.config.exists())
        self.assertFalse(self.dest.exists())

    def test_upgrade_preserves_factory_producer_and_ros_transport(self):
        self.apply()
        original = self.config.read_text().replace('START_HAND_PRODUCER=0','START_HAND_PRODUCER=1')
        original += 'export IMAGE_SOURCE=ros\n'
        self.config.write_text(original)
        self.apply(dict(self.req, mode='upgrade', camera='ros', sha=self.commit('new')))
        self.assertEqual(self.config.read_text(),original)

    def test_preserve_operator_site_file_on_publish_failure(self):
        self.config.parent.mkdir(parents=True)
        with self.assertRaisesRegex(RuntimeError,'publish'):
            with target.site_guard(self.config,{'ROBOT_ID':'999'},None):
                raise RuntimeError('publish error')
        self.assertFalse(self.config.exists())
        with self.assertRaisesRegex(RuntimeError,'publish'):
            with target.site_guard(self.config,{'ROBOT_ID':'999'},None):
                self.config.write_text('# edited\n')
                raise RuntimeError('publish error')
        self.assertEqual(self.config.read_text(),'# edited\n')

    def test_core_wizard_against_isolated_target(self):
        key = self.root/'ephemeral'
        command('ssh-keygen','-q','-t','ed25519','-N','','-f',key)
        def transport(conn, stage, payload, stream=None):
            if stage == 'inspect': return target.inspect_host(payload)
            if stage == 'plan': return target.plan(payload)
            if stage == 'enroll':
                self.assertEqual(target.plan(payload),payload['approved'])
                with patch.object(target.os,'getuid',return_value=self.home.stat().st_uid):
                    target.enroll(self.home,payload['pub'])
            else:
                self.assertEqual(stage,'apply')
                target.apply_release(payload,payload['approved'],stream)
        def answers(prompt):
            if '型号' in prompt: return 's3'
            if '数据父目录' in prompt: return str(self.data)
            if 'backend' in prompt: return 'cpu'
            if '核实目标' in prompt: return 'autolife-robot-999/999'
            return ''
        @contextmanager
        def login(conn): yield conn
        with patch.object(wizard,'ROOT',self.src), patch.object(wizard.Connection,'login',login), \
             patch.object(wizard.Connection,'worker',transport), patch.object(wizard.Connection,'prove_key',side_effect=[False,True,True]) as proof, \
             patch('builtins.input',side_effect=answers), patch.object(sys.stdin,'isatty',return_value=True), \
             redirect_stdout(io.StringIO()):
            for mode in ('install','upgrade'):
                wizard.main(['--mode',mode,'--robot-id','999','--host','example.invalid','--user','demo',
                             '--port','2222','--identity',str(key),'--conda',str(self.conda)])
            self.assertEqual(proof.call_count,3)  # Fresh verification after enrollment; no re-enrollment on upgrade.
        self.assertEqual(len((self.home/'.ssh/authorized_keys').read_text().splitlines()),1)
        self.assertEqual(target.checkout(self.dest)['sha'], self.sha)

    def test_new_workstation_or_network_only_checks_identity_even_during_collection(self):
        self.apply()
        site = self.config.read_bytes()
        (self.dest/'operator-change').touch()
        pid = target.PROC/'3210'
        pid.mkdir(parents=True)
        (pid/'cmdline').write_bytes(b'python3\0/collector/record_lerobot_official.py\0')
        key = self.root/'another-workstation'
        command('ssh-keygen','-q','-t','ed25519','-N','','-f',key)
        stages = []
        def transport(conn, stage, req):
            stages.append(stage)
            if stage == 'identity': return target.identity(req)
            self.assertEqual(stage,'enroll')
            self.assertEqual(req['approved'],target.identity(req))
            with patch.object(target.os,'getuid',return_value=self.home.stat().st_uid):
                target.enroll(self.home,req['pub'])
        @contextmanager
        def login(conn): yield conn
        with patch.object(wizard.Connection,'login',login), patch.object(wizard.Connection,'worker',transport), \
             patch.object(wizard.Connection,'prove_key',side_effect=[False,True,True]), patch.object(target,'idle',side_effect=AssertionError), \
             patch.object(wizard,'snapshot',side_effect=AssertionError), patch.object(target,'plan',side_effect=AssertionError), \
             patch('builtins.input',return_value='autolife-robot-999/999'), patch.object(sys.stdin,'isatty',return_value=True), \
             redirect_stdout(io.StringIO()):
            for host in ('new-lan.example.invalid','second-lan.example.invalid'):
                wizard.main(['--mode','connect','--host',host,'--user','demo','--robot-id','999','--port','22','--identity',str(key)])
        self.assertEqual(stages,['identity','enroll','identity'])
        self.assertEqual(self.config.read_bytes(),site)
        self.assertEqual(command('git','-C',self.dest,'rev-parse','HEAD'),self.sha)
        self.assertTrue((self.dest/'operator-change').exists())
        self.assertEqual((self.home/'test-probe-calls').read_text().splitlines(),['create'])


class AuthenticationTests(unittest.TestCase):
    def test_prepare_key_offline_displays_only_the_actual_public_half(self):
        with tempfile.TemporaryDirectory() as tmp:
            key = Path(tmp)/'identity'
            command('ssh-keygen','-q','-t','ed25519','-N','','-f',key)
            Path(str(key)+'.pub').unlink()  # Recover public material even if the companion file is missing.
            with patch.object(wizard.Connection,'login',side_effect=AssertionError), redirect_stdout(io.StringIO()) as log:
                wizard.main(['--prepare-key','--identity',str(key)])
            self.assertIn(wizard.public_key(key),log.getvalue())
            self.assertIn('SHA256:',log.getvalue())
            self.assertNotIn('BEGIN OPENSSH PRIVATE KEY',log.getvalue())

    def test_real_keys_deduplicate_and_never_weaken_restricted_authorizations(self):
        with tempfile.TemporaryDirectory() as tmp:
            home = Path(tmp); key = home/'private'
            command('ssh-keygen','-q','-t','ed25519','-N','','-f',key)
            value = wizard.public_key(key)
            (home/'.ssh').mkdir(mode=0o700)
            authorized = home/'.ssh/authorized_keys'
            before = b'# unrelated operator entry' # deliberately missing the final newline
            authorized.write_bytes(before)
            authorized.chmod(0o660)
            with self.assertRaisesRegex(ValueError,'Unsafe authorized_keys'): target.enroll(home,value)
            self.assertEqual(authorized.read_bytes(), before)
            authorized.chmod(0o600)
            target.enroll(home,value); target.enroll(home,value)
            self.assertEqual(authorized.read_bytes(),before+b'\n'+value.encode()+b' collector-workstation\n')
            restricted = f'from="127.0.0.1",restrict {value} previous\n'.encode()
            authorized.write_bytes(restricted)
            target.enroll(home,value)
            self.assertEqual(authorized.read_bytes(),restricted)
            authorized.unlink(); authorized.symlink_to(key)
            original = hashlib.sha256(key.read_bytes()).digest()
            with self.assertRaises(OSError): target.enroll(home,value)
            self.assertEqual(hashlib.sha256(key.read_bytes()).digest(),original)

    def test_verification_is_independent_and_disables_password(self):
        conn = wizard.Connection('example.invalid','demo','2222',Path(__file__),Path('/unused'))
        with patch.object(subprocess,'run',return_value=subprocess.CompletedProcess([],0,'robot-999\n')) as run:
            self.assertTrue(conn.prove_key('robot-999'))
        args = run.call_args.args[0]
        for value in ('none','ControlMaster=no','StrictHostKeyChecking=yes','PasswordAuthentication=no',
                      'KbdInteractiveAuthentication=no','IdentitiesOnly=yes','PreferredAuthentications=publickey'):
            self.assertIn(value,args)
        self.assertNotIn(str(conn.socket),args)
        self.assertEqual(args[args.index('-F')+1],'/dev/null')
        self.assertEqual(args[args.index('-i')+1],str(conn.key))

    def test_worker_command_preserves_quoted_fields_and_raw_binary_stdin(self):
        # Replace just the SSH transport with a local POSIX shell; keep the exact remote argv and stdin.
        with tempfile.TemporaryDirectory() as tmp:
            helper = Path(tmp)/'remote.py'
            payload = {"directory": "operator's site (new)", "note": "站点 345"}
            helper.write_text('import hashlib,json,sys\nprint(json.dumps([sys.argv[1], json.loads(sys.argv[2]), '
                              'hashlib.sha256(sys.stdin.buffer.read()).hexdigest()]))\n')
            blob = bytes(range(256))
            conn = wizard.Connection('example.invalid','demo','22',Path(tmp)/'no-key',Path(tmp)/'socket')
            run = wizard.checked
            def local_shell(args, **kwargs):
                self.assertEqual(args[-2],conn.host)
                return run(['sh','-c',args[-1]], **kwargs)
            with (Path(tmp)/'bundle').open('w+b') as stream, patch.object(wizard,'WORKER',helper), patch.object(wizard,'checked',local_shell):
                stream.write(blob); stream.seek(0)
                self.assertEqual(conn.worker('plan',payload,stream=stream),
                                 ['plan',payload,hashlib.sha256(blob).hexdigest()])

    def test_offline_preview_never_starts_ssh_or_touches_identity(self):
        with tempfile.TemporaryDirectory() as tmp:
            key = Path(tmp)/'missing'/'id'
            with patch.object(wizard.Connection,'login',side_effect=AssertionError), redirect_stdout(io.StringIO()):
                wizard.main(['--mode','install','--robot-id','999','--host','::1','--user','demo','--port','22',
                             '--identity',str(key),'--dry-run'])
            self.assertFalse(key.parent.exists())
        for host in ('-oX', 'x;touch', 'https://robot', '192.168.1.999'):
            with self.assertRaises(ValueError): wizard.host_name(host)


if __name__ == '__main__':
    unittest.main()
