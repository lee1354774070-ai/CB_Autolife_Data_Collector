"""Exercise the installer/upgrade contract with disposable homes and real Git. No robot/network."""
from contextlib import contextmanager, nullcontext, redirect_stderr, redirect_stdout
import fcntl
import hashlib
import io
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

from scripts import _deploy_target as target
from scripts import deploy_collector as wizard
from scripts import deploy_site
from scripts.deploy_env_state import install_target, marker_for, prefix_id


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
        self.conda.write_text('#!/bin/sh\nif [ "$1" = config ]; then echo \'{"offline":false}\'; else printf "%s\\n" "$HOME/conda"; fi\n')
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
        hardware = patch.object(target.gpu, 'device', return_value=None)
        self.hardware = hardware.start(); self.addCleanup(hardware.stop)
        command('git', 'init', '-q', '-b', 'main', self.src)
        self.sha = self.commit('first')
        self.req = dict(mode='install', robot_id='999', user='demo', conda=str(self.conda), sha=self.sha,
                        data=str(self.data), model='s3', domain='0', camera='auto', env_name='collector',
                        backend='cpu', helper='', clone='', allow_local=True)

    def commit(self, label):
        (self.src / 'revision.txt').write_text(label)
        command('git', '-C', self.src, 'add', '.')
        command('git', '-C', self.src, '-c', 'user.email=offline@test.invalid', '-c', 'user.name=Offline',
                'commit', '-qm', label)
        return command('git', '-C', self.src, 'rev-parse', 'HEAD')

    def bundle(self, ref='HEAD'):
        with tempfile.TemporaryDirectory(dir=self.root) as tmp:
            file = Path(tmp) / 'release.bundle'
            command('git', '-C', self.src, 'bundle', 'create', file, ref)
            return io.BytesIO(file.read_bytes())

    def apply(self, req=None):
        req = req or self.req
        with redirect_stdout(io.StringIO()):
            target.apply_release(req, target.plan(req), self.bundle(req.get('source_ref', 'HEAD')))

    def branch_request(self, answers, log=None):
        old = target.checkout(self.dest)
        branches = {k:v[1] for k,v in target.branch_refs(self.dest).items()}
        with patch.object(wizard,'ROOT',self.src), patch('builtins.input',side_effect=answers), redirect_stdout(log or io.StringIO()):
            choice = wizard.choose_upgrade_branch(old, branches, command('git','-C',self.src,'rev-parse','HEAD'))
        if choice is not None:
            branch, ref, sha, _ = choice
            return dict(self.req,mode='upgrade',target_branch=branch,source_ref=ref,sha=sha)

    def test_s2_install_upgrade_and_rejection_of_unknown_models(self):
        self.req['model'] = 's2'
        with patch.object(target.wrists, "preview") as probe:
            self.apply()
            probe.assert_not_called()
        self.assertEqual(target.site(self.config)[0]['ROBOT_TYPE'], 'autolife_s2')
        upgrade = dict(self.req, mode='upgrade', sha=self.commit('upgrade'))
        self.apply(upgrade)
        self.assertEqual(target.checkout(self.dest)['sha'], upgrade['sha'])
        invalid = self.config.read_bytes().replace(b'ROBOT_TYPE=autolife_s2', b'ROBOT_TYPE=unknown')
        self.config.write_bytes(invalid)
        with self.assertRaisesRegex(ValueError, 'site.env differs .*ROBOT_TYPE'):
            target.plan(upgrade)
        found = dict(target.inspect_host(upgrade), interpreters=[], factory={'ROBOT_TYPE':'autolife_s2'})
        with self.assertRaisesRegex(ValueError, 'Unsupported ROBOT_TYPE=.*unknown.*site.env'):
            wizard.settings(Mock(), upgrade, found, False)
        with self.assertRaisesRegex(ValueError, 'Unsupported factory chassis'):
            wizard.settings(Mock(), self.req, dict(found, site={}, factory={'ROBOT_TYPE':'unknown'}), False)
        self.assertEqual(self.config.read_bytes(), invalid)
        self.assertEqual(self.good_data.read_bytes(), b'never touch recorded data')

    def test_343_switch_to_main_removes_only_previous_local_name_and_uses_named_source(self):
        self.apply()
        self.assertEqual(target.site(self.config)[0]['ROBOT_TYPE'], 'autolife_s3')
        original_site = self.config.read_bytes()
        field = 'collector/s3-camera-640'
        command('git','-C',self.dest,'switch','-c',field)
        command('git','-C',self.dest,'-c','user.name=Operator','-c','user.email=t@local.invalid',
                'commit','--allow-empty','-m','field calibration')
        private = target.checkout(self.dest)['sha']
        command('git','-C',self.dest,'branch','another-site',self.sha)
        command('git','-C',self.dest,'update-ref','refs/remotes/origin/'+field,private)
        newer = self.commit('published main')
        command('git','-C',self.src,'switch','-c','desktop-experiment')
        desktop = self.commit('must not be deployed')
        # No matching field source. Even an explicit main cannot FF the private
        # field branch. Switching to main instead retires its name, not its commit.
        req = self.branch_request(['keep','main','main'])
        self.assertEqual((req['source_ref'],req['sha']), ('refs/heads/main',newer))
        self.apply(req)
        self.assertEqual(target.checkout(self.dest), dict(branch='main',sha=newer))
        self.assertEqual(set(target.branch_refs(self.dest)), {'main','another-site'})
        self.assertEqual(command('git','-C',self.dest,'rev-parse','refs/remotes/origin/'+field),private)
        self.assertEqual(command('git','-C',self.dest,'rev-parse','refs/collector/rollback/'+private), private)
        self.assertEqual(target.checkout(self.src), dict(branch='desktop-experiment',sha=desktop))
        self.assertEqual(self.config.read_bytes(), original_site)
        self.assertEqual(self.good_data.read_bytes(), b'never touch recorded data')

    def test_keep_robot_only_branch_requires_explicit_source_and_preserves_main(self):
        self.apply()
        command('git','-C',self.dest,'switch','-c','field-only')
        newer = self.commit('next main')
        self.assertIsNone(self.branch_request(['keep','','exit']))
        self.assertEqual(target.checkout(self.dest), dict(branch='field-only',sha=self.sha))
        self.apply(self.branch_request(['','main']))
        self.assertEqual(target.checkout(self.dest), dict(branch='field-only',sha=newer))
        self.assertEqual(command('git','-C',self.dest,'rev-parse','main'), self.sha)

    def test_other_creates_branch_at_same_sha_then_keeps_using_cached_origin(self):
        self.apply()
        ref = 'refs/remotes/origin/camera/test'
        command('git','-C',self.src,'update-ref',ref,self.sha)
        log = io.StringIO()
        self.apply(self.branch_request(['other','1'],log))
        self.assertIn(f'1. camera/test  [new on robot; {ref}]',log.getvalue())
        self.assertIn('2. main  [current; refs/heads/main]',log.getvalue())
        self.assertEqual(target.checkout(self.dest), dict(branch='camera/test',sha=self.sha))
        sibling = self.commit('camera candidate')
        command('git','-C',self.src,'update-ref',ref,sibling)
        self.commit('unrelated workstation HEAD')
        req = self.branch_request(['keep'])
        self.assertEqual(req['source_ref'], ref)
        self.apply(req)
        self.assertEqual(target.checkout(self.dest), dict(branch='camera/test',sha=sibling))
        self.assertEqual(set(target.branch_refs(self.dest)), {'camera/test'})
        self.assertEqual(target.branch_refs(self.src)['main'][1],target.checkout(self.src)['sha'])

    def test_changed_previous_branch_not_deleted_after_switch(self):
        self.apply()
        command('git','-C',self.dest,'switch','-c','field')
        newer = self.commit('main updated')
        req = self.branch_request(['other','main'])
        prune = target.remove_previous_branch
        def operator_commit(repo, old, current):
            command('git','-C',repo,'update-ref','refs/heads/field',newer,self.sha)
            prune(repo,old,current)
        with patch.object(target,'remove_previous_branch',side_effect=operator_commit), \
             self.assertRaisesRegex(ValueError,'cleanup did not finish: Previous robot branch changed'):
            self.apply(req)
        self.assertEqual(target.checkout(self.dest),dict(branch='main',sha=newer))
        self.assertEqual(target.branch_refs(self.dest)['field'][1],newer)
        self.assertEqual(self.good_data.read_bytes(),b'never touch recorded data')

    def test_other_reports_unsupported_source_and_excludes_it_from_numbered_choices(self):
        self.apply()
        command('git','-C',self.src,'switch','-c','legacy')
        (self.src/'scripts/setup_collector_env.py').unlink()
        self.commit('old layout')
        command('git','-C',self.src,'switch','main')
        log = io.StringIO()
        self.assertIsNone(self.branch_request(['other','legacy','exit'],log))
        self.assertIn('1. main  [current;',log.getvalue())
        self.assertNotRegex(log.getvalue(),r'\d+\. legacy ')
        self.assertIn('Unavailable workstation sources (missing Collector deployment files): legacy',log.getvalue())
        self.assertEqual(set(target.branch_refs(self.dest)),{'main'})

    def test_prune_refuses_old_branch_in_use_or_missing_recovery_point(self):
        self.apply()
        old = dict(branch='field',sha=self.sha)
        command('git','-C',self.dest,'worktree','add','-b','field',self.root/'second',self.sha)
        current = target.checkout(self.dest)
        with self.assertRaisesRegex(ValueError,'another worktree'):
            target.remove_previous_branch(self.dest,old,current)
        command('git','-C',self.dest,'worktree','remove',self.root/'second')
        with self.assertRaises(subprocess.CalledProcessError):
            target.remove_previous_branch(self.dest,old,current)
        self.assertIn('field',target.branch_refs(self.dest))

    def test_changed_destination_occupied_worktree_and_invalid_refs_do_not_activate(self):
        self.apply()
        command('git','-C',self.dest,'switch','-c','field')
        newer = self.commit('next main')
        req = self.branch_request(['main'])
        plan = target.plan(req)
        # Destination disappears without changing the current checkout.
        command('git','-C',self.dest,'branch','-d','main')
        with self.assertRaisesRegex(ValueError,'changed since confirmation'):
            target.apply_release(req,plan,self.bundle(req['source_ref']))
        command('git','-C',self.dest,'worktree','add','-b','main',self.root/'other worktree',self.sha)
        with self.assertRaisesRegex(ValueError,'another worktree'):
            target.plan(req)
        for branch in ('--detach','@{-1}','a..b','HEAD','main:other'):
            with self.subTest(branch=branch), self.assertRaisesRegex(ValueError,'branch name'):
                target.plan(dict(req,target_branch=branch))
        with self.assertRaisesRegex(ValueError,'bundle source'):
            target.plan(dict(req,source_ref='refs/tags/not-a-branch'))
        self.assertEqual(target.checkout(self.dest), dict(branch='field',sha=self.sha))
        self.assertNotEqual(newer,self.sha)

    def test_switch_refuses_to_clobber_ignored_file_and_restores_original_branch(self):
        self.apply()
        command('git','-C',self.dest,'switch','-c','field')
        (self.dest/'.git/info').mkdir(exist_ok=True)
        (self.dest/'.git/info/exclude').write_text('operator.txt\n')
        (self.dest/'operator.txt').write_text('do not overwrite')
        (self.src/'operator.txt').write_text('incoming')
        self.commit('adds colliding file')
        with self.assertRaises((ValueError, subprocess.CalledProcessError)):
            self.apply(self.branch_request(['main']))
        self.assertEqual(target.checkout(self.dest), dict(branch='field',sha=self.sha))
        self.assertEqual(command('git','-C',self.dest,'rev-parse','main'), self.sha)
        self.assertEqual((self.dest/'operator.txt').read_text(),'do not overwrite')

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

    def gpu_upgrade(self):
        """Real disposable Git checkouts/site files; stand-ins only for hardware and package installs."""
        self.apply()
        active = self.home/'conda/envs/lerobot'
        active.with_name('collector').rename(active)
        (active/'conda-meta').mkdir()
        (active/'conda-meta/history').write_text('original environment')
        self.config.write_bytes(self.config.read_bytes().replace(b'envs/collector/bin/python', b'envs/lerobot/bin/python').replace(b'export JPEG_DECODER=opencv\n',b'')
                                + b'# operator calibration\nexport EXTRA=unchanged\n')
        command('git','-C',self.dest,'switch','-c','collector/s3-camera-640')
        (self.src/'scripts/deploy_gpu.py').touch()
        (self.src/'scripts/setup_collector_env.py').write_text(INSTALLER + """
if action == 'create' and '--recovery-for' in args:
    import json, shutil, os
    assert os.environ['CONDA_ALWAYS_COPY'] == 'true'
    py.unlink(); shutil.copy2(sys.executable, py)
    prefix = py.parents[1]; st = prefix.stat()
    record = dict(status='ready',stage='packages',prefix_id=[st.st_dev,st.st_ino],
                  recovery_for=args[args.index('--recovery-for')+1],
                  spec=dict(prefix=str(prefix), backend=args[args.index('--backend')+1],clone=args[args.index('--clone')+1]))
    marker = prefix.parent/('.collector-setup-'+name+'.json')
    marker.write_text(json.dumps(record)); marker.chmod(0o600)
""")
        self.commit('supports private repair')
        req = dict(self.branch_request(['main']), env_name='lerobot', backend='auto')
        self.hardware.return_value = dict(name='fixture GPU',driver='550.90.07')
        imports = patch.object(target,'probe_python',return_value=dict(py312=True,sdk=True))
        imports.start(); self.addCleanup(imports.stop)
        probe = patch.object(target.gpu,'probe_jpeg',side_effect=lambda p: 'CPU build' if p==active else '')
        self.jpeg = probe.start(); self.addCleanup(probe.stop)
        return active, req

    def test_343_auto_repairs_cpu_build_without_changing_original_or_other_site_fields(self):
        active, req = self.gpu_upgrade()
        occupied = active.with_name('collector_nvjpeg')
        occupied.mkdir(); (occupied/'mine').touch()
        state = target.plan(req)
        prefix = active.with_name('collector_nvjpeg_2')
        self.assertEqual(state['runtime']['name'],prefix.name)
        self.assertEqual(state['runtime']['clone'],str(active))
        self.assertEqual(state['settings']['JPEG_DECODER'],'nvjpeg')
        self.assertFalse(prefix.exists())
        self.apply(req)
        self.assertEqual(target.site(self.config)[0]['LEROBOT_PY'],str(prefix/'bin/python'))
        self.assertIn(b'# operator calibration\nexport EXTRA=unchanged\n',self.config.read_bytes())
        self.assertEqual(target.checkout(self.dest),dict(branch='main',sha=req['sha']))
        self.assertTrue((occupied/'mine').exists())
        self.assertEqual((active/'conda-meta/history').read_text(),'original environment')
        self.assertEqual(self.good_data.read_bytes(),b'never touch recorded data')
        # Next run uses the verified prefix. No second clone/download.
        again = target.plan(dict(req, env_name=prefix.name))
        self.assertEqual((again['environment'],again['package_access'],again['changes']),('check',None,{}))

    def test_failed_gpu_activation_restores_site_and_reuses_only_verified_private_clone(self):
        active, req = self.gpu_upgrade()
        before = self.config.read_bytes()
        with patch.object(target,'activate_upgrade',side_effect=ValueError('activation blocked')), self.assertRaisesRegex(ValueError,'activation blocked'):
            self.apply(req)
        self.assertEqual(self.config.read_bytes(),before)
        self.assertEqual(target.checkout(self.dest)['branch'],'collector/s3-camera-640')
        state = target.plan(req)
        self.assertEqual((state['runtime']['name'],state['environment'],state['package_access']),('collector_nvjpeg','check',None))
        self.apply(req)
        self.assertEqual((active/'conda-meta/history').read_text(),'original environment')

    def test_nvjpeg_failure_never_falls_back_or_deletes_branch(self):
        active, req = self.gpu_upgrade()
        before = self.config.read_bytes()
        self.hardware.return_value['driver'] = '520.61.05'
        with self.assertRaisesRegex(ValueError,'driver|Driver'): self.apply(req)
        self.assertFalse(active.with_name('collector_nvjpeg').exists())
        # A currently working decoder on an older driver does not require cu126.
        self.jpeg.side_effect = lambda p: ''
        self.assertEqual(target.plan(req)['environment'],'check')
        self.hardware.return_value['driver'] = '550.90.07'
        self.jpeg.side_effect = lambda p: 'CPU build' if p==active else 'GPU decode mismatch'
        with self.assertRaisesRegex(ValueError,'decode mismatch'): self.apply(req)
        self.assertEqual(self.config.read_bytes(),before)
        self.assertEqual(target.checkout(self.dest)['branch'],'collector/s3-camera-640')
        self.assertEqual(self.good_data.read_bytes(),b'never touch recorded data')

    def test_private_repair_obeys_offline_policy_free_space_and_receipt_ownership(self):
        active, req = self.gpu_upgrade()
        prefix = active.with_name('collector_nvjpeg')
        marker = marker_for(prefix)
        self.conda.write_text(self.conda.read_text().replace('"offline":false','"offline":true'))
        with patch.object(target.shutil, 'disk_usage', return_value=Mock(free=1024)):
            with self.assertRaisesRegex(ValueError, '16 GiB'): target.plan(req)
        self.assertFalse(prefix.exists())
        prefix.joinpath('bin').mkdir(parents=True)
        (prefix/'bin/python').touch()
        rec = dict(status='failed', stage='packages', prefix_id=prefix_id(prefix), recovery_for=str(active),
                   spec=dict(prefix=str(prefix), clone=str(active), backend='nvjpeg'))
        marker.write_text(json.dumps(rec)); marker.chmod(0o600)
        state = target.plan(req)
        self.assertEqual((state['runtime']['name'], state['environment'], state['package_access']),
                         (prefix.name,'resume','offline'))
        with patch.object(target.subprocess,'run',side_effect=RuntimeError('intercept')) as run:
            with self.assertRaisesRegex(RuntimeError,'intercept'): target.qualify(self.src, state)
        args = run.call_args.args[0]
        self.assertEqual(args[args.index('--package-access')+1], 'offline')
        self.assertIn('--resume',args)
        marker.write_text(json.dumps(dict(rec,prefix_id=[-1,-1])))
        self.assertEqual(target.plan(req)['runtime']['name'],'collector_nvjpeg_2')

    def test_fresh_gpu_environment_allowed_only_without_a_vendor_sdk_requirement(self):
        active, req = self.gpu_upgrade()
        with patch.object(target,'probe_python',return_value={'py312':False,'sdk':False}):
            self.assertEqual(target.gpu_environment(req, active, 'check', sdk=False)['clone'],'')
            with self.assertRaisesRegex(ValueError,'required camera SDK'):
                target.gpu_environment(req, active, 'check', sdk=True)
        self.assertFalse(active.with_name('collector_nvjpeg').exists())

    def test_legacy_launcher_path_is_displayed_but_enter_selects_recommendation(self):
        self.apply()
        self.config.unlink()
        script = self.dest/'start_lerobot_official_collect.sh'
        script.write_text('OUTPUT_BASE_DIR="${OUTPUT_BASE_DIR:-${HOME}/nas}"\n')
        command('git','-C',self.dest,'-c','user.email=t@local.invalid','-c','user.name=test','commit','-am','legacy default')
        req = dict(self.req,mode='upgrade')
        with patch.object(target,'probe_python',return_value={}), patch.object(target,'factory_settings',return_value={}):
            found = target.discover(req)
        conn = Mock()
        conn.worker.side_effect = lambda phase, q: {'disk':target.storage(q['path'],self.home,allow_create=q['create'],home_only=q['home_only'])}
        with patch('builtins.input',return_value='') as prompt, redirect_stdout(io.StringIO()) as log:
            picked = wizard.select_storage(conn,req,found)
        prompt.assert_called_once()
        self.assertIn(f'{self.home}/nas (launcher default)', log.getvalue())
        self.assertEqual(picked['previous_data'], str(self.home/'nas'))
        self.assertEqual(picked['data'],str(self.home/'collector_data'))
        self.assertFalse(Path(picked['data']).exists())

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
        with patch.object(target, 'qualify') as check, self.assertRaisesRegex(ValueError,'Bundle ref'):
            command('git','-C',self.src,'switch','--detach',self.sha)
            self.apply(req)
        check.assert_not_called()
        alt = self.commit('diverged local')
        command('git','-C',self.src,'switch','main'); self.apply(req)
        command('git','-C',self.src,'switch','--detach',alt)
        with patch.object(target,'qualify') as check, self.assertRaisesRegex(ValueError,'fast-forward'):
            self.apply(dict(req,sha=alt))
        check.assert_not_called(); self.assertEqual(target.checkout(self.dest)['sha'],newer)

    def test_untracked_notes_do_not_block_but_busy_mount_and_branch_guards_remain(self):
        self.apply()
        req = dict(self.req, mode='upgrade')
        (self.dest/'operator.txt').touch()
        self.apply(req)
        self.assertTrue((self.dest/'operator.txt').is_file())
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
        with patch.object(target, 'qualify', side_effect=lambda *_: (self.dest/'revision.txt').write_text('new operator edit')):
            with self.assertRaisesRegex(ValueError, 'changed after review'):
                self.apply(req)
        self.assertEqual(command('git','-C',self.dest,'rev-parse','HEAD'), self.sha)
        self.assertEqual((self.dest/'revision.txt').read_text(), 'new operator edit')

    def test_367_keep_archives_only_approved_conflict_and_preserves_untracked_backup(self):
        self.apply()
        launcher = 'start_lerobot_official_collect.sh'
        original = (self.dest/launcher).read_bytes()
        local = original + b'# fallback to system Python\n'
        (self.dest/launcher).write_bytes(local)
        bak = self.dest/(launcher+'.bak-20261209')
        bak.write_bytes(original)
        (self.src/launcher).write_bytes(original + b'# read the site helper\n')
        new = self.commit('new launcher')
        req = self.branch_request(['keep'])
        with patch('builtins.input', return_value=''), self.assertRaisesRegex(ValueError,'not approved'):
            self.apply(req)
        self.assertEqual((self.dest/launcher).read_bytes(), local)
        self.assertFalse((self.home/'.collector-upgrade-backups').exists())
        with patch('builtins.input', return_value='backup') as answer:
            self.apply(req)
        answer.assert_called_once()
        self.assertEqual(target.checkout(self.dest), dict(sha=new, branch='main'))
        self.assertEqual((self.dest/launcher).read_bytes(), (self.src/launcher).read_bytes())
        archived, = (self.home/'.collector-upgrade-backups').glob('*/'+launcher)
        self.assertEqual(archived.read_bytes(), local)
        self.assertEqual(bak.read_bytes(), original)
        self.assertEqual(self.good_data.read_bytes(), b'never touch recorded data')

    def test_switch_and_other_keep_unrelated_staged_unstaged_and_untracked_files(self):
        path = 'notes.txt'
        (self.src/path).write_text('upstream')
        self.req['sha'] = self.commit('notes')
        self.apply()
        command('git','-C',self.dest,'switch','-c','field')
        (self.dest/path).write_text('staged')
        command('git','-C',self.dest,'add',path)
        (self.dest/path).write_text('working')
        bak = self.dest/'notes.bak'
        bak.write_text('unchanged')
        self.commit('new main revision')
        for picks in (['main'], ['other','next-site']):
            if picks[0] == 'other':
                command('git','-C',self.src,'switch','-c','next-site')
                self.commit('another release')
            req = self.branch_request(picks)
            with patch('builtins.input',side_effect=AssertionError('unrelated edit prompted')):
                self.apply(req)
            self.assertEqual(command('git','-C',self.dest,'show',':notes.txt'), 'staged')
            self.assertEqual((self.dest/path).read_text(), 'working')
            self.assertEqual(bak.read_text(), 'unchanged')
            self.assertEqual(target.checkout(self.dest)['sha'], req['sha'])

    def test_overlapping_staged_and_untracked_changes_are_never_discarded(self):
        self.apply()
        live = self.dest/'revision.txt'
        live.write_text('operator')
        command('git','-C',self.dest,'add','revision.txt')
        (self.src/'extra.py').write_text('upstream')
        self.commit('new release')
        req = self.branch_request(['keep'])
        with self.assertRaisesRegex(ValueError,'revision.txt'):
            self.apply(req)
        self.assertEqual(command('git','-C',self.dest,'show',':revision.txt'), 'operator')
        command('git','-C',self.dest,'restore','--staged','--','revision.txt')
        extra = self.dest/'extra.py'
        extra.write_bytes(b'important untracked file')
        with patch('builtins.input',return_value='backup'), self.assertRaises((ValueError,subprocess.CalledProcessError)):
            self.apply(req)
        self.assertEqual(target.checkout(self.dest)['sha'],self.sha)
        self.assertEqual(live.read_text(),'operator')
        self.assertEqual(extra.read_bytes(),b'important untracked file')

    def test_conflicting_edit_changed_after_approval_is_preserved(self):
        self.apply()
        live = self.dest/'revision.txt'
        live.write_text('approved edit')
        self.commit('update')
        req = self.branch_request(['keep'])
        with patch('builtins.input',return_value='backup'), \
             patch.object(target,'qualify',side_effect=lambda *_: live.write_text('later edit')), \
             self.assertRaisesRegex(ValueError,'changed after review'):
            self.apply(req)
        self.assertEqual(live.read_text(),'later edit')
        self.assertFalse((self.home/'.collector-upgrade-backups').exists())
        self.assertEqual(target.checkout(self.dest)['sha'],self.sha)

    def test_main_switch_conflict_preserves_original_bytes_and_old_branch_recovery(self):
        self.apply()
        command('git','-C',self.dest,'switch','-c','field')
        (self.dest/'revision.txt').write_bytes(b'\x00operator bytes\xff')
        self.commit('target branch update')
        req = self.branch_request(['main'])
        with patch('builtins.input', return_value='backup'):
            self.apply(req)
        archived, = (self.home/'.collector-upgrade-backups').glob('*/revision.txt')
        self.assertEqual(archived.read_bytes(), b'\x00operator bytes\xff')
        self.assertEqual((self.dest/'revision.txt').read_text(), 'target branch update')
        self.assertEqual(target.checkout(self.dest)['branch'], 'main')
        self.assertEqual(command('git','-C',self.dest,'rev-parse',target.rollback_ref(self.sha)), self.sha)

    def test_direct_launcher_uses_site_helper_and_respects_explicit_override(self):
        self.config.parent.mkdir(parents=True)
        self.config.write_text('export ROBOT_PY=/usr/bin/python3\nexport LEROBOT_PY=/unused\nexport JPEG_DECODER=nvjpeg\n')
        env = dict(os.environ, LEROBOT_PY='/existing', JPEG_DECODER='opencv', ROBOT_TYPE='autolife_s2',
                   IMAGE_SOURCE='shm', WITH_UPPER_WAIST='1', WITH_WAIST='1')
        env.pop('ROBOT_PY', None)
        for override in (None, '/explicit/python'):
            if override:
                env['ROBOT_PY'] = override
            # Both waist flags intentionally exit before any hardware or data access.
            run = subprocess.run(['bash','-x',wizard.ROOT/'start_lerobot_official_collect.sh'],
                                 env=env, capture_output=True, text=True)
            self.assertEqual(run.returncode, 2)
            self.assertIn('WITH_UPPER_WAIST', run.stderr)
            if not override:
                self.assertIn('+ export ROBOT_PY=/usr/bin/python3', run.stderr)
            else:
                self.assertNotIn('+ export ROBOT_PY=/usr/bin/python3', run.stderr)
                self.assertNotIn('deploy_site.py', run.stderr)

    def test_direct_launcher_resolves_chassis_transport_and_decoder_independently(self):
        self.config.parent.mkdir(parents=True)
        # Observe the actual shell environment on its deliberate pre-hardware exit.
        hook = self.home/'observe.bash'
        hook.write_text("""trap 'printf "%s|%s|%s\\n" "${ROBOT_TYPE:-}" "${IMAGE_SOURCE:-}" "${JPEG_DECODER:-}"' EXIT\n""")
        for site_type, site_source, overrides, expected in (
            ('autolife_s3', 'alshm', {'JPEG_DECODER':'opencv'}, 'autolife_s3|alshm|opencv'),
            ('autolife_s2', 'shm', {}, 'autolife_s2|shm|nvjpeg'),
            ('autolife_s3', 'alshm', {'ROBOT_TYPE':'autolife_s2','IMAGE_SOURCE':'ros'}, 'autolife_s2|ros|'),
            ('autolife_s2', 'ros', {'ROBOT_TYPE':'autolife_s3'}, 'autolife_s3|ros|'),
            ('autolife_s2', 'ros', {'IMAGE_SOURCE':'alshm'}, 'autolife_s2|alshm|nvjpeg'),
        ):
            with self.subTest(site=site_type, source=site_source, overrides=overrides):
                self.config.write_text(f"export ROBOT_TYPE={site_type}\nexport IMAGE_SOURCE={site_source}\n"
                                       "export JPEG_DECODER=nvjpeg\n")
                env = dict(os.environ, HOME=str(self.home), BASH_ENV=str(hook), LEROBOT_PY='/already/set',
                           ROBOT_PY='/usr/bin/python3', WITH_WAIST='1', WITH_UPPER_WAIST='1')
                for key in ('ROBOT_TYPE','IMAGE_SOURCE','JPEG_DECODER'):
                    env.pop(key, None)
                run = subprocess.run(['bash',wizard.ROOT/'start_lerobot_official_collect.sh'],
                                     env={**env,**overrides}, capture_output=True, text=True, timeout=5)
                self.assertEqual(run.returncode, 2, run.stderr)
                self.assertIn('cannot both be 1', run.stderr)
                self.assertEqual(run.stdout.strip(), expected)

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
        with self.assertRaisesRegex(ValueError,'already decoded'):
            target.plan(dict(self.req, mode='upgrade', camera='ros', backend='nvjpeg'))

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

    def test_runtime_edit_preserves_format_and_never_overwrites_a_concurrent_edit(self):
        self.config.parent.mkdir(parents=True)
        original = b"# factory\r\n  export LEROBOT_PY='/old path'  # recorder\r\nEXTRA=1\r\n"
        self.config.write_bytes(original); self.config.chmod(0o640)
        previous, digest = target.site(self.config)
        changes = dict(LEROBOT_PY='/new path', JPEG_DECODER='nvjpeg')
        with target.site_guard(self.config, {}, digest, changes):
            self.assertEqual(self.config.read_bytes(),
                             original.replace(b'/old path',b'/new path') + b'export JPEG_DECODER=nvjpeg\r\n')
        self.assertEqual(self.config.stat().st_mode & 0o777, 0o640)
        self.assertEqual(command(sys.executable,'-IB',wizard.ROOT/'scripts/deploy_site.py'), '/new path\nnvjpeg')
        with self.config.open('a') as out:
            out.write('export ROBOT_PY=/usr/bin/python3\n')
        self.assertEqual(command(sys.executable,'-IB',wizard.ROOT/'scripts/deploy_site.py'), '/new path\nnvjpeg\n/usr/bin/python3')
        with self.assertRaisesRegex(ValueError,'Only verified'):
            deploy_site.edit_settings(original, {'ROBOT_ID':'changed'}, previous)
        digest = target.site(self.config)[1]
        actual_exchange = deploy_site.exchange
        def edit_before_swap(a,b):
            self.config.write_text('# operator changed before activation\n')
            actual_exchange(a,b)
        with patch.object(deploy_site,'exchange') as swap:
            swap.side_effect = lambda a,b: (edit_before_swap if swap.call_count == 1 else actual_exchange)(a,b)
            with self.assertRaisesRegex(ValueError,'changed before activation'):
                with target.site_guard(self.config,{},digest,{'JPEG_DECODER':'opencv'}):
                    self.fail('checkout must not activate')
        self.assertEqual(self.config.read_text(),'# operator changed before activation\n')

    def wrist_release(self):
        helper = Path(target.wrists.__file__)
        (self.src/'scripts'/helper.name).write_bytes(helper.read_bytes())
        self.sha = self.req['sha'] = self.commit('wrist support')
        return dict(action='install', layout='rewired', hubs=['8','7'], serials=['LEFT','RIGHT'], digest='a'*64)

    def test_wrist_setup_requires_matching_release_and_explicit_consent(self):
        old = self.sha
        info = self.wrist_release()
        with patch.object(wizard, 'ROOT', self.src), redirect_stdout(io.StringIO()), \
             patch('builtins.input', side_effect=['', 'yes']) as prompt:
            for preview in (None, dict(action='unverified', reason='missing'), dict(info,action='ready')):
                self.assertFalse(wizard.review_wrists(preview, self.sha))
            self.assertFalse(wizard.review_wrists(info, old))
            prompt.assert_not_called()
            self.assertFalse(wizard.review_wrists(info, self.sha))
            self.assertTrue(wizard.review_wrists(info, self.sha))
        with patch.object(target.wrists, 'preview', return_value=info), patch.object(target, 'configure_wrists') as configure:
            self.apply(dict(self.req,apply_wrist=False))
            configure.assert_not_called()
            self.apply(dict(self.req,mode='upgrade',apply_wrist=True))
            configure.assert_called_once()
            self.assertEqual(configure.call_args.args[0]['wrist'], info)

    def test_wrist_recheck_after_password_and_pinned_helper(self):
        info = self.wrist_release()
        with patch.object(target.wrists, 'preview', return_value=info):
            state = target.plan(self.req)
            self.apply()
        # A local file on the robot is never executed with sudo.
        (self.dest/'scripts/hand_sensor_ports.py').write_text('not the helper')
        with patch.object(target.wrists, 'preview', return_value=info) as probe, \
             patch.object(target, 'git', return_value=Path(target.wrists.__file__).read_text().rstrip()) as git, \
             patch.object(target.subprocess, 'run') as run:
            target.configure_wrists(state, (self.data,))
            self.assertEqual(run.call_args_list[0].args[0], ['sudo', '-v'])
            cmd = run.call_args.args[0]
            self.assertEqual(cmd[:6], ['sudo', '-n', '--', '/usr/bin/python3', '-IBS', '-c'])
            self.assertEqual(cmd[6], Path(target.wrists.__file__).read_text())
            self.assertEqual(cmd[7:], ['--install','LEFT','RIGHT','--review',info['digest']])
            run.reset_mock()
            probe.return_value = dict(info, serials=['RIGHT','LEFT'])
            with self.assertRaisesRegex(ValueError, 'topology changed'):
                target.configure_wrists(state, (self.data,))
            run.assert_called_once_with(['sudo', '-v'], check=True)
            run.reset_mock()
            git.return_value = 'edited'
            with self.assertRaisesRegex(ValueError, 'differs'):
                target.configure_wrists(state, (self.data,))
            run.assert_not_called()

    def test_core_wizard_against_isolated_target(self):
        wrist = self.wrist_release()
        key = self.root/'ephemeral'
        command('ssh-keygen','-q','-t','ed25519','-N','','-f',key)
        sessions, prompts = [], []
        def transport(conn, stage, payload, stream=None):
            if stage == 'identity': return target.identity(payload)
            if stage == 'presence': return self.dest.exists()
            if stage == 'inspect':
                return dict(target.inspect_host(payload), factory={'ROBOT_TYPE':'autolife_s3','ROS_DOMAIN_ID':'13'},
                            interpreters=[], branches={k:v[1] for k,v in target.branch_refs(self.dest).items()} if self.dest.exists() else {})
            if stage == 'storage':
                try:
                    return {'disk':target.storage(payload['path'], self.home, allow_create=payload['create'],
                                                  home_only=payload['home_only'])}
                except ValueError as exc:
                    return {'error':str(exc)}
            if stage == 'plan': return target.plan(payload)
            if stage == 'teleop':
                self.assertTrue(stream.read().startswith(b'"""Observe'))
                self.assertEqual(payload['robot_id'], '999')
                return
            if stage == 'enroll':
                self.assertEqual(target.plan(payload),payload['approved'])
                with patch.object(target.os,'getuid',return_value=self.home.stat().st_uid):
                    target.enroll(self.home,payload['pub'])
            else:
                self.assertEqual(stage,'apply')
                self.assertEqual(payload['apply_wrist'], len(sessions) == 1)
                target.apply_release(payload,payload['approved'],stream)
        def answers(prompt):
            prompts.append(prompt)
            if 'address' in prompt.lower():
                self.assertEqual(prompt, "Enter your robot's IP address: ")
                return 'demo@example.invalid:2222'
            if 'Existing deployment' in prompt: return 'main'
            if 'Upgrade branch:' in prompt: self.fail('branch choice was already made')
            if 'Desired recording directory' in prompt: return str(self.home/'cancelled new') if len(sessions) == 3 else ''
            if 'Wiring verified' in prompt: return 'yes' if len(sessions) != 2 else ''
            if 'Is this the target robot?' in prompt: return {1:'', 2:'YES', 3:'exit'}[len(sessions)]
            return ''
        @contextmanager
        def login(conn):
            sessions.append((conn.user, conn.host, conn.port))
            yield conn
        with patch.object(wizard,'ROOT',self.src), patch.object(wizard.Connection,'login',login), \
             patch.object(target.wrists,'preview',return_value=wrist), patch.object(target,'configure_wrists') as configure, \
             patch.object(wizard.Connection,'worker',transport), patch.object(wizard.Connection,'prove_key',side_effect=[False,True,True]) as proof, \
             patch('builtins.input',side_effect=answers), patch.object(sys.stdin,'isatty',return_value=True), \
             redirect_stdout(io.StringIO()) as log:
            argv = ['--identity',str(key),'--conda',str(self.conda)]
            wizard.main(argv)
            command('git','-C',self.dest,'switch','-c','collector/s3-camera-640')
            wizard.main(argv)
            original = self.config.read_bytes()
            wizard.main(argv)  # Pick a different directory, then cancel at final confirmation.
            self.assertFalse((self.home/'cancelled new').exists())
            self.assertEqual(self.config.read_bytes(), original)
            self.assertEqual(proof.call_count,3)  # Fresh verification after enrollment; no re-enrollment on upgrade.
            configure.assert_called_once()  # Neither a skip nor a cancelled confirmation writes rules.
        self.assertEqual(log.getvalue().count('S3 wrist aliases verified'), 1)
        self.assertEqual(log.getvalue().count('S3 wrist aliases NOT VERIFIED'), 1)
        self.assertEqual(len((self.home/'.ssh/authorized_keys').read_text().splitlines()),1)
        self.assertEqual(target.checkout(self.dest)['sha'], self.sha)
        self.assertEqual(sessions,[('demo','example.invalid','2222')]*3)
        self.assertEqual(log.getvalue().count('COLLECTOR DEPLOYMENT SUCCESSFUL'), 2)
        self.assertEqual(log.getvalue().count(f'Verified release: {self.sha}'), 2)
        self.assertIn("After verification: DELETE robot-local branch 'collector/s3-camera-640'",log.getvalue())
        self.assertIn('Robot branch: collector/s3-camera-640 -> main',log.getvalue())
        self.assertEqual(set(target.branch_refs(self.dest)),{'main'})
        self.assertIn('Target robot: autolife-robot-999 (ID 999) at demo@example.invalid:2222', log.getvalue())
        self.assertNotRegex(log.getvalue() + '\n'.join(prompts), r'[\u3400-\u9fff]')
        self.assertFalse(any('Chassis model' in p or 'ROS domain' in p or 'Recorder environment name' in p for p in prompts))
        self.assertEqual(target.site(self.config)[0]['ROS_DOMAIN_ID'], '13')
        self.assertEqual(target.site(self.config)[0]['OUTPUT_BASE_DIR'], str(self.home/'collector_data'))
        self.assertEqual(sum('Desired recording directory' in p for p in prompts), 3)
        self.assertIn(f"Recording directory change: {self.home}/collector_data -> {self.home}/cancelled new", log.getvalue())

    def test_edit_settings_eof_and_exit_do_not_apply_and_failure_names_step_and_reason(self):
        who = dict(host='autolife-robot-367', user='ubuntu', robot_id='367')
        plan = dict(storage=dict(mount=dict(target='/', source='fixture', fstype='ext4')), dest='/checkout',
                    environment='create', settings={'LEROBOT_PY':'/collector/python'}, sdk=True, package_access=None,
                    runtime=dict(backend='cpu',hardware=None))
        def settings(conn, req, host, advanced):
            req.update(model='s3', domain='0', data='/data', create_data=False, backend='auto', clone='', helper='', camera='auto')
        for answers, failure, status in ((['edit','settings','exit'], None, 0), ([EOFError()], None, 1),
                                         (['yes'], 'No space left on device', 1), ([''], None, 0)):
            with self.subTest(answers=answers):
                phases = []
                def worker(conn, phase, req, **kwargs):
                    phases.append(phase)
                    if phase == 'apply' and failure: raise RuntimeError(failure)
                    if phase == 'teleop': raise RuntimeError('ROS probe timed out')
                    return {'identity':who, 'inspect':{'code':None}, 'plan':plan, 'apply':None}[phase]
                with patch.object(wizard,'ROOT',self.src), patch.object(wizard.Connection,'login',return_value=nullcontext()), \
                     patch.object(wizard.Connection,'worker',worker), patch.object(wizard,'settings',side_effect=settings) as configure, \
                     patch.object(wizard,'authorize_key') as enroll, patch.object(sys.stdin,'isatty',return_value=True), \
                     patch('builtins.input',side_effect=answers), redirect_stdout(io.StringIO()) as out, redirect_stderr(io.StringIO()) as err:
                    self.assertEqual(wizard.cli(['--mode','install','--host','test.invalid']), status)
                if answers[0] == 'edit':
                    self.assertEqual([c.args[-1] for c in configure.call_args_list], [False, True])
                if 'apply' not in phases:
                    enroll.assert_not_called()
                ok = 'apply' in phases and not failure
                self.assertEqual(out.getvalue().count('COLLECTOR DEPLOYMENT SUCCESSFUL'), int(ok))
                self.assertEqual(err.getvalue().count('COLLECTOR DEPLOYMENT FAILED'), int(bool(status)))
                if ok:
                    self.assertIn('Teleop inputs: NOT VERIFIED', out.getvalue())
                elif failure:
                    self.assertIn('Step: Transfer, install and verify the release', err.getvalue())
                    self.assertIn('Reason: ' + failure, err.getvalue())
                elif status:
                    self.assertIn('Reason: Terminal input closed', err.getvalue())

    def test_standalone_teleop_streams_only_probe_even_on_an_older_release(self):
        self.apply()
        # This disposable previous release does not contain check_teleop.py.
        # A quiet setup helper emulates the vendor ROS shell (no hardware).
        helper = self.dest / 'scripts/source_ros_env.sh'
        helper.write_text('export RMW_IMPLEMENTATION=placeholder\n')
        package = self.dest/'collector'
        package.mkdir()
        (package/'__init__.py').write_text('PROVENANCE = "installed commit"\n')
        command('git', '-C', self.dest, 'add', 'collector', 'scripts/source_ros_env.sh')
        command('git', '-C', self.dest, '-c', 'user.name=Offline', '-c', 'user.email=test@local.invalid',
                'commit', '-qm', 'fixture ROS setup')
        helper.write_text('exit 99 # unverified operator change must not run during passive checks\n')
        (self.dest/'sitecustomize.py').write_text('raise SystemExit(99)\n')
        (package/'__init__.py').write_text('raise SystemExit(98)\n')
        with self.config.open('a') as cfg:
            cfg.write('export VR_INPUT_TOPIC=/custom_buttons\nexport RMW_IMPLEMENTATION=selected_rmw\n')
        phases = []
        def transport(conn, phase, req, stream=None):
            phases.append(phase)
            if phase == 'identity':
                return target.identity(req)
            self.assertEqual(phase, 'teleop')
            self.assertEqual(stream.read(), wizard.TELEOP_PROBE.read_bytes())
            self.assertEqual(req['teleop_seconds'], 1)
            check = (b'from collector import PROVENANCE; assert PROVENANCE == "installed commit"; '
                     b'import os,sys; assert os.environ["VR_INPUT_TOPIC"] == "/custom_buttons"; '
                     b'assert os.environ["RMW_IMPLEMENTATION"] == "selected_rmw"; '
                     b'assert sys.argv[1:] == ["--robot-id","999","--domain","0","--seconds","1"]')
            target.check_teleop(req, check)
        with patch.object(wizard.Connection, 'login', return_value=nullcontext()), \
             patch.object(wizard.Connection, 'worker', transport), patch.object(sys.stdin, 'isatty', return_value=True), \
             patch('builtins.input', return_value='yes'), redirect_stdout(io.StringIO()) as log:
            wizard.main(['--host','demo@example.invalid','--check-teleop','--teleop-seconds','1'])
        self.assertEqual(phases, ['identity','teleop'])
        self.assertNotIn('DEPLOYMENT SUCCESSFUL', log.getvalue())
        self.assertFalse((self.home/'.ssh/authorized_keys').exists())
        self.assertEqual(self.good_data.read_bytes(), b'never touch recorded data')

    @unittest.skipUnless(os.getenv('COLLECTOR_TEST_TELEOP_ROS') == '1', 'requires local ROS and collector Python')
    def test_real_streamed_teleop_probe_can_import_the_installed_release(self):
        command('git', 'clone', '-q', '--local', wizard.ROOT, self.dest)
        # Keep the real probe and schema, but use this host's installed DDS backend on loopback.
        setup = self.dest/'scripts/source_ros_env.sh'
        setup.write_text('source /opt/ros/jazzy/setup.bash\nexport ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST\nexport ROS_STATIC_PEERS=\n')
        command('git','-C',self.dest,'add','scripts/source_ros_env.sh')
        command('git','-C',self.dest,'-c','user.name=Offline','-c','user.email=test@local.invalid',
                'commit','-qm','loopback ROS fixture')
        self.config.parent.mkdir(parents=True)
        self.config.write_text(f'ROBOT_ID=999\nROS_DOMAIN_ID=216\nLEROBOT_PY={sys.executable}\n')
        target.check_teleop(dict(self.req, teleop_seconds=1), wizard.TELEOP_PROBE.read_bytes())

    def test_access_only_and_invalid_options_do_not_start_ros_or_ssh(self):
        with patch.object(wizard.Connection,'login',side_effect=AssertionError), redirect_stdout(io.StringIO()):
            wizard.main(['--dry-run', '--check-teleop', '--teleop-seconds', '1'])
            for args in (['--check-teleop','--shell'], ['--mode','connect','--check-teleop'],
                         ['--teleop-seconds','31'], ['--teleop-seconds','0']):
                with self.assertRaises(SystemExit):
                    wizard.arguments(args)

    def test_unmounted_nas_and_home_directory_created_only_after_approval_before_setup(self):
        with self.assertRaisesRegex(ValueError, 'missing mount'):
            target.storage(str(self.home/'nas'), self.home, allow_create=True)
        (self.home/'nas').mkdir()
        with self.assertRaisesRegex(ValueError, 'missing mount'):
            target.storage(str(self.home/'nas'), self.home)
        path = self.home/'collector_data'
        req = dict(self.req, data=str(path), create_data=True, allow_local=False)
        with self.assertRaisesRegex(ValueError, 'explicit consent'):
            target.plan(req)
        req['allow_local'] = True
        receipt = target.plan(req)
        self.assertTrue(receipt['storage']['create'])
        self.assertFalse(path.exists())
        with self.assertRaisesRegex(ValueError, 'changed since selection'):
            target.plan(dict(req,storage_expected=dict(receipt['storage'], local=False)))
        (self.home/'fail-probe').touch()
        with self.assertRaises(subprocess.CalledProcessError):
            target.apply_release(req, receipt, self.bundle())
        self.assertTrue(path.is_dir())
        self.assertEqual(list(path.iterdir()), [])
        self.assertFalse(self.config.exists())
        self.assertFalse(self.dest.exists())
        (self.home/'fail-probe').unlink()
        self.apply(req)
        self.assertTrue(path.is_dir())
        self.assertEqual(self.good_data.read_bytes(),b'never touch recorded data')

    def storage_choice(self, req, answers, log):
        host = target.inspect_host(req)
        def worker(stage, q):
            self.assertEqual(stage, 'storage')
            try:
                return {'disk':target.storage(q['path'], self.home, allow_create=q['create'], home_only=q['home_only'])}
            except ValueError as exc:
                return {'error':str(exc)}
        conn = Mock()
        conn.worker.side_effect = worker
        with patch('builtins.input', side_effect=answers), redirect_stdout(log):
            return wizard.select_storage(conn, req, host)

    def test_352_unmounted_nas_can_be_replaced_with_home_without_touching_old_episodes(self):
        self.mock[2].return_value = 'autolife-robot-352'
        self.req['robot_id'] = '352'
        self.apply()
        nas = self.home/'nas'
        self.data.rename(nas)
        original = self.config.read_bytes().replace(shlex.quote(str(self.data)).encode(), shlex.quote(str(nas)).encode())
        original += b'# keep site customization\nexport VR_SPEECH=0\n'
        self.config.write_bytes(original)
        req = dict(self.req, mode='upgrade', sha=self.commit('new release'))
        log = io.StringIO()
        req.update(self.storage_choice(req, [''], log))
        path = self.home/'collector_data'
        self.assertIn(f'Current recording directory: {nas} (site.env)', log.getvalue())
        self.assertIn(f'Recommended recording directory: {path}', log.getvalue())
        self.assertNotIn('Cannot use', log.getvalue())
        retry_log = io.StringIO()
        self.assertEqual(self.storage_choice(req, ['keep', ''], retry_log)['data'], str(path))
        self.assertIn('Possible missing mount', retry_log.getvalue())
        self.assertFalse(path.exists())
        approved = target.plan(req)
        self.assertEqual(approved['changes'], {'OUTPUT_BASE_DIR':str(path)})
        self.assertEqual(self.config.read_bytes(), original)
        with self.assertRaisesRegex(ValueError, 'changed since selection'):
            target.plan(dict(req, previous_data='/different/previous'))
        (nas/'old task').mkdir()
        with (nas/'old task/.official_session.lock').open('w') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            with self.assertRaisesRegex(ValueError, 'lock is busy'):
                target.apply_release(req, approved, self.bundle())
        self.assertFalse(path.exists())
        with redirect_stdout(io.StringIO()):
            target.apply_release(req, approved, self.bundle())
        self.assertEqual(list(path.iterdir()), [])
        self.assertEqual(self.config.read_bytes(), original.replace(shlex.quote(str(nas)).encode(), shlex.quote(str(path)).encode()))
        self.assertEqual((nas/self.good_data.name).read_bytes(), b'never touch recorded data')

    def test_custom_directory_requires_review_and_failed_activation_restores_site(self):
        self.apply()
        original = self.config.read_bytes()
        req = dict(self.req, mode='upgrade', sha=self.commit('new release'))
        custom = self.home/'new custom location'/'recordings'
        req.update(self.storage_choice(req, ['relative/path', str(custom)], io.StringIO()))
        with self.assertRaisesRegex(ValueError, 'reviewed|already exist'):
            target.plan({k:v for k,v in req.items() if k != 'previous_data'})
        def fail(*_):
            self.assertEqual(target.site(self.config)[0]['OUTPUT_BASE_DIR'], str(custom))
            raise ValueError('fixture activation failed')
        with patch.object(target, 'activate_upgrade', side_effect=fail), self.assertRaisesRegex(ValueError, 'fixture activation failed'):
            self.apply(req)
        self.assertEqual(self.config.read_bytes(), original)
        self.assertEqual(self.good_data.read_bytes(), b'never touch recorded data')
        self.assertTrue(custom.is_dir())  # Approved empty directory is safe to reuse after a failed activation.
        req.update(self.storage_choice(req, [str(custom)], io.StringIO()))
        self.apply(req)
        self.assertEqual(target.site(self.config)[0]['OUTPUT_BASE_DIR'], str(custom))

    def test_fresh_factory_reruns_after_sdk_failure_and_never_activates_early(self):
        layout = dict(domain="0", media={"id":"a"*64}, arm={"id":"b"*64})
        spec = dict(version="3.0.7+build0",filename="autolife_robot_sdk-3.0.7+build0-cp312-cp312-linux_x86_64.whl")
        host = dict(target.inspect_host(self.req), factory={"ROBOT_TYPE":"s3","ROS_DOMAIN_ID":"0"},
                    interpreters=[],factory_layout=layout,factory_sdk=spec)
        req = self.req.copy()
        with patch.object(wizard,"select_storage",return_value={}), patch("builtins.input",side_effect=AssertionError), \
                redirect_stdout(io.StringIO()):
            wizard.settings(Mock(),req,host,False)
        self.assertEqual((req["clone"],req["container_sdk"],req["camera"]),("",spec,"alshm"))
        prefix = self.home/"conda/envs/collector"
        with patch.object(target.host_setup,"factory",return_value=layout), patch.object(target.host_setup,"sdk_spec",return_value=spec):
            state = target.plan(req)
            self.assertEqual((state["environment"],state["container_sdk"]),("create",spec))
            with patch.object(target,"qualify",side_effect=ValueError("Corrupt SDK")), self.assertRaisesRegex(ValueError,"Corrupt SDK"):
                target.apply_release(req,state,self.bundle())
            self.assertFalse(self.dest.exists())
            self.assertFalse(self.config.exists())
            (prefix/"bin").mkdir(parents=True)
            (prefix/"bin/python").touch(mode=0o700)
            with self.assertRaisesRegex(ValueError,"unmanaged"): target.plan(req)
            marker_for(prefix).write_text(json.dumps(dict(status="ready",prefix_id=prefix_id(prefix),spec={"prefix":str(prefix)})))
            marker_for(prefix).chmod(0o600)
            again=target.plan(req)
            self.assertEqual(again["environment"],"check")
            with patch.object(target.subprocess,"run"), patch.object(target.host_setup,"install_sdk") as attach:
                target.qualify(self.src,again)
            attach.assert_called_once_with(prefix,layout,spec)
            with patch.object(target,"qualify"):
                target.apply_release(req,again,self.bundle())
            self.assertEqual(target.git(self.dest,"rev-parse","HEAD"),self.sha)
            self.assertEqual(target.site(self.config)[0]["ROBOT_TYPE"],"autolife_s3")
            self.assertEqual(self.good_data.read_bytes(),b"never touch recorded data")

    def test_proven_sdk_clone_and_helper_need_no_technical_prompts(self):
        from unittest.mock import Mock
        prefix = self.home/'conda/envs/robot_env_v3'
        data = dict(path=str(self.home/'collector_data'), local=True, create=True, mount={'target':'/'})
        host = dict(home=str(self.home),base=str(self.home/'conda'),site={},site_digest=None,
                    envs=['robot_env_v3'], alshm=True, legacy=False,
                    factory={'ROBOT_TYPE':'autolife_s3'}, interpreters=[
                        dict(path=str(prefix/'bin/python'), py312=True, sdk=True, helper=True, cloneable=True)])
        conn = Mock()
        conn.worker.return_value={'disk':data}
        req=dict(mode='install', robot_id='367')
        with patch('builtins.input',return_value='') as prompt, redirect_stdout(io.StringIO()):
            wizard.settings(conn,req,host,False)
        self.assertEqual(prompt.call_args_list[0].args, (f"Desired recording directory [{self.home}/collector_data]: ",))
        prompt.assert_called_once()
        self.assertEqual((req['clone'],req['helper'],req['domain']),(str(prefix),str(prefix/'bin/python'),'0'))
        self.assertTrue(req['expect_sdk'])
        self.assertTrue(req['home_only'] and req['allow_local'])
        self.assertEqual(conn.worker.call_count,1)
        self.assertEqual(conn.worker.call_args.args[1]['path'], data['path'])

    def test_367_legacy_failed_clone_preserved_even_if_it_contains_python(self):
        prefix = self.home/'conda/envs/collector'
        source = prefix.with_name('robot_env_v3')
        (source/'bin').mkdir(parents=True)
        (source/'bin/python').write_text('original SDK')
        (source/'bin/python').chmod(0o700)
        clone = str(source)
        marker = marker_for(prefix)
        marker.write_text(json.dumps(dict(status='failed', spec=dict(version=1, prefix=str(prefix), clone=clone))))
        marker.chmod(0o600)
        req = dict(self.req, clone=clone)
        self.assertEqual(target.plan(req)['environment'], 'resume')  # Only v1 marker, no target.
        (prefix/'bin').mkdir(parents=True)
        (prefix/'bin/python').write_text('untrusted partial Python')
        before = marker.read_bytes()
        with self.assertRaisesRegex(ValueError, 'Incomplete install'):
            target.plan(req)
        # Never borrow even a working namesake from an unrelated operator.
        prefix.with_name('collector_retry').mkdir()
        with patch.object(target, 'probe_python', side_effect=lambda p: dict(
                path=p, py312=True, sdk=p==str(source/'bin/python'), helper=True, cloneable=True)) as probed:
            found = target.discover(req)
        self.assertNotIn(str(prefix/'bin/python'), [c.args[0] for c in probed.call_args_list])
        self.assertEqual(found['install_target'], 'collector_retry2')
        found['factory'] = {'ROBOT_TYPE': 'autolife_s3'}
        with patch('builtins.input', side_effect=AssertionError), patch.object(wizard, 'select_storage', return_value={}), redirect_stdout(io.StringIO()):
            wizard.settings(Mock(), req, found, False)
        self.assertEqual(req['clone'], clone)
        self.assertEqual(req['env_name'], 'collector_retry2')
        self.assertEqual(req['recovery_for'], str(prefix))
        self.assertEqual(target.plan(req)['environment'], 'create')
        self.assertEqual((prefix/'bin/python').read_text(), 'untrusted partial Python')
        self.assertEqual(marker.read_bytes(), before)
        self.assertEqual((source/'bin/python').read_text(), 'original SDK')
        # If the fallback name was claimed between selection and approval, fail closed.
        prefix.with_name('collector_retry2').mkdir()
        with self.assertRaisesRegex(ValueError, 'Recovery target changed'):
            target.plan(req)

    def test_workstation_rerun_selects_the_same_failed_retry_and_forwards_resume(self):
        original = self.home / 'conda/envs/collector'
        retry, vendor = (original.with_name(n) for n in ('collector_retry', 'robot_env_v3'))
        for path in (original, retry, vendor):
            (path/'bin').mkdir(parents=True)
            (path/'bin/python').touch(mode=0o700)
        spec = dict(version=1, clone=str(vendor), prefix=str(original))
        for path, extra in ((original, {}), (retry, dict(stage='packages', prefix_id=prefix_id(retry),
                                                         recovery_for=str(original)))):
            marker_for(path).write_text(json.dumps(dict(status='failed', spec=dict(spec, prefix=str(path)), **extra)))
            marker_for(path).chmod(0o600)
        req = self.req.copy()
        with patch.object(target, 'probe_python', side_effect=lambda p: dict(
                path=p, py312=True, sdk=p==str(vendor/'bin/python'), helper=True, cloneable=True)):
            found = target.discover(req)
        found['factory'] = {'ROBOT_TYPE': 'autolife_s3'}
        with patch('builtins.input', side_effect=AssertionError), patch.object(wizard, 'select_storage', return_value={}), redirect_stdout(io.StringIO()):
            wizard.settings(Mock(), req, found, False)
        self.assertEqual((req['env_name'], req['recovery_for'], req['clone']), (retry.name, str(original), str(vendor)))
        state = target.plan(req)
        self.assertEqual(state['environment'], 'resume')
        with patch.object(target.subprocess, 'run') as qualify:
            target.qualify(self.src, state)
        cmd = qualify.call_args_list[0].args[0]
        self.assertIn('--resume', cmd)
        self.assertEqual(cmd[cmd.index('--name')+1], retry.name)
        self.assertEqual(cmd[cmd.index('--clone')+1], str(vendor))
        self.assertEqual(cmd[cmd.index('--recovery-for')+1], str(original))

    def test_new_package_checkpoint_resumes_only_matching_inode_and_install(self):
        prefix = self.home/'conda/envs/collector'
        (prefix/'bin').mkdir(parents=True)
        (prefix/'bin/python').write_text('working Python')
        (prefix/'bin/python').chmod(0o700)
        marker_for(prefix).write_text(json.dumps(dict(status='failed', stage='packages', prefix_id=prefix_id(prefix),
            spec=dict(prefix=str(prefix), clone=None))))
        marker_for(prefix).chmod(0o600)
        self.assertEqual(target.plan(self.req)['environment'], 'resume')
        self.assertEqual(install_target(prefix), 'collector')
        prefix.rename(prefix.with_name('original'))
        (prefix/'bin').mkdir(parents=True)
        (prefix/'bin/python').write_text('operator environment')
        self.assertEqual(install_target(prefix), 'collector_retry')
        with self.assertRaisesRegex(ValueError, 'Incomplete install'):
            target.plan(self.req)
        self.assertEqual((prefix/'bin/python').read_text(), 'operator environment')

    def test_mount_replaced_during_qualification_blocks_code_site_and_data_creation(self):
        volume = self.home/'approved-volume'
        volume.mkdir()
        path = volume/'team'/'collector_data'
        req = dict(self.req,data=str(path),create_data=True)
        approved = target.plan(req)
        original, changed = target.mounts, False
        def mounts(anchor=None):
            rows = original(anchor)
            return [dict(row,id=987654321) for row in rows] if changed else rows
        def swap(*_):
            nonlocal changed
            self.assertTrue(path.is_dir())  # On the approved volume, before environment setup.
            volume.rename(self.home/'unmounted-volume')
            volume.mkdir()
            changed = True
        with patch.object(target,'mounts',side_effect=mounts), patch.object(target,'qualify',side_effect=swap):
            with self.assertRaisesRegex(ValueError, 'mount changed'):
                target.apply_release(req, approved, self.bundle())
        self.assertFalse(path.exists())
        self.assertTrue((self.home/'unmounted-volume/team/collector_data').is_dir())
        self.assertFalse(self.config.exists())
        self.assertFalse(self.dest.exists())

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
             patch('builtins.input',return_value='yes'), patch.object(sys.stdin,'isatty',return_value=True), \
             redirect_stdout(io.StringIO()) as log:
            for host in ('new-lan.example.invalid','second-lan.example.invalid'):
                wizard.main(['--mode','connect','--host',host,'--user','demo','--robot-id','999','--port','22','--identity',str(key)])
        self.assertEqual(stages,['identity','enroll','identity'])
        self.assertNotIn('DEPLOYMENT SUCCESSFUL', log.getvalue())
        self.assertEqual(self.config.read_bytes(),site)
        self.assertEqual(command('git','-C',self.dest,'rev-parse','HEAD'),self.sha)
        self.assertTrue((self.dest/'operator-change').exists())
        self.assertEqual((self.home/'test-probe-calls').read_text().splitlines(),['create'])


class AuthenticationTests(unittest.TestCase):
    def test_review_rejects_typos_and_old_token_before_explicit_exit(self):
        conn = wizard.Connection('fd00::1', 'ubuntu', '22', Path('key'), Path('socket'))
        who = dict(host='autolife-robot-367', robot_id='367')
        with patch('builtins.input', side_effect=['y', 'autolife-robot-367/367', ' exit ']) as read, redirect_stdout(io.StringIO()) as log:
            self.assertEqual(wizard.confirm_target(conn, who), 'exit')
        self.assertEqual(read.call_count, 3)
        self.assertIn('ubuntu@[fd00::1]:22', log.getvalue())
        self.assertIn('Cancelled;', log.getvalue())
        self.assertIn('(yes/edit/exit) [yes]', read.call_args.args[0])

    def test_edit_address_closes_previous_connection_and_rechecks_pinned_identity(self):
        opened, verified = [], []
        @contextmanager
        def login(conn):
            opened.append(('open', conn.host))
            try: yield
            finally: opened.append(('close', conn.host))
        def identity(conn, phase, req):
            self.assertEqual((phase, req['robot_id']), ('identity', '367'))
            verified.append(conn.host)
            return dict(host='autolife-robot-367', user=conn.user, robot_id='367')
        with patch.object(wizard.Connection, 'login', login), patch.object(wizard.Connection, 'worker', identity), \
             patch.object(wizard, 'authorize_key') as enroll, patch.object(sys.stdin, 'isatty', return_value=True), \
             patch('builtins.input', side_effect=['edit', 'new.invalid', 'exit']), redirect_stdout(io.StringIO()) as log:
            self.assertEqual(wizard.cli(['--mode','connect','--host','old.invalid','--robot-id','367']), 0)
        self.assertEqual(verified, ['old.invalid', 'new.invalid'])
        self.assertEqual(opened, [(event, h) for h in verified for event in ('open', 'close')])
        enroll.assert_not_called()
        self.assertNotIn('SUCCESSFUL', log.getvalue())

    def test_real_child_diagnostic_survives_ssh_and_nested_installer_exit(self):
        for stream in (True, False):
            with self.subTest(stream=stream), redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                msg = ('ERROR: Offline cache incomplete. Supply the missing packages locally.\n'
                       "Deployment stopped: Command ['installer'] returned non-zero exit status 1.\n"
                       'Shared connection to test.invalid closed.')
                with self.assertRaisesRegex(RuntimeError, '^Offline cache incomplete'):
                    wizard.checked([sys.executable,'-c','import sys; print(sys.argv[1], file=sys.stderr); sys.exit(1)',msg],
                                   capture=not stream, stream_output=stream)

    def test_lost_ssh_receipt_cannot_be_reported_as_success(self):
        self.assertEqual(wizard.failure_reason(b'Data directory ready: /somewhere\nChecking ROS imports, JPEG decode ...\n',
                                               'subprocess exited with status 3'), 'subprocess exited with status 3')
        result = subprocess.CompletedProcess([], 255, b'', b'Connection reset by peer\n')
        with patch.object(subprocess, 'run', return_value=result), redirect_stderr(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, '255; the remote result is unconfirmed.*Connection reset'):
                wizard.checked(['ssh', 'unused'], capture=True)

    def test_new_workstation_creates_keypair_without_reprompting_to_derive_its_public_half(self):
        with tempfile.TemporaryDirectory() as tmp:
            key = Path(tmp)/'workstation'/ 'id_ed25519'
            sysrun = wizard.checked
            def keygen(cmd, **kw):
                self.assertNotIn('-y',cmd)
                return sysrun([*cmd,'-q','-N',''],**kw)
            with patch.object(wizard,'checked',side_effect=keygen), redirect_stdout(io.StringIO()):
                value = wizard.public_key(key)
            self.assertEqual(wizard.public_key(key),value)
            self.assertEqual(len(value.split()),2)

    def test_ssh_failure_can_retry_in_place_but_never_bypasses_host_verification(self):
        with tempfile.TemporaryDirectory() as tmp:
            conn = wizard.Connection('example.invalid','demo','22',Path(tmp)/'no-key',Path(tmp)/'socket')
            results = [subprocess.CompletedProcess([],255),subprocess.CompletedProcess([],0)]
            with patch.object(subprocess,'run',side_effect=results) as run, patch('builtins.input',return_value='retry'), redirect_stdout(io.StringIO()):
                with conn.login() as session:
                    self.assertIs(conn,session)
            for call in run.call_args_list:
                self.assertIn('StrictHostKeyChecking=ask',call.args[0])
                self.assertNotIn('StrictHostKeyChecking=no',call.args[0])
            self.assertIn('ProxyCommand=false',conn.session())

    def test_bilingual_release_guides_cover_options_anchors_and_shell_syntax(self):
        for suffix in ('', '_zh'):
            root = wizard.ROOT
            guide = (root/'docs'/f'NEW_ROBOT_DEPLOYMENT{suffix}.md').read_text()
            ref = (root/'docs'/f'PARAMETER_REFERENCE{suffix}.md').read_text()
            for text in ('(yes/edit/exit) [yes]', '(keep/main/other/exit) [keep]', 'connect/keep/main/other/exit',
                         'Desired recording directory [/home/ubuntu/collector_data]:',
                         'COLLECTOR DEPLOYMENT SUCCESSFUL', 'COLLECTOR DEPLOYMENT FAILED'):
                self.assertIn(text, guide)
                self.assertIn(text, (root/f'README{suffix}.md').read_text())
            self.assertIn('keep/main/other/exit',ref)
            self.assertIn('refs/collector/rollback/<old-sha>',guide)
            for anchor in ('wizard','new-robot','existing-robot','gpu-repair','existing-access','after-install','live-input','stationary'):
                self.assertIn(f'id="{anchor}"', guide)
            for opt in ('--mode','--host','--robot-id','--port','--user','--shell','--backend','--advanced','--identity',
                        '--conda','--prepare-key','--dry-run','--check-teleop','--teleop-seconds'):
                self.assertIn(f'`{opt}`', ref)
            for code in re.findall(r'^```bash\n(.*?)^```', guide, re.S|re.M):
                subprocess.run(['bash','-n'],input=code,text=True,check=True)
        self.assertIn('[简体中文](README_zh.md)', (wizard.ROOT/'README.md').read_text())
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

    def test_apply_moves_binary_without_pty_and_forwards_tty_for_prompt(self):
        import shlex
        with tempfile.TemporaryDirectory() as tmp:
            home = Path(tmp)
            conn = wizard.Connection('test.invalid', 'operator', '22', home/'key', home/'socket')
            blob = bytes(range(256))
            seen = []
            original = wizard.checked
            def transport(args, **kw):
                phase, request = shlex.split(args[-1])[-2:]
                path = home/('.collector-deploy-' + json.loads(request)['bundle_id'] + '.bundle')
                seen.append(phase)
                if phase == 'apply':
                    self.assertIn('-tt', args)
                    self.assertIsNone(kw['stdin'])
                    self.assertEqual(path.read_bytes(), blob)
                    self.assertEqual(path.stat().st_mode & 0o777, 0o600)
                    raise RuntimeError('operator declined')
                self.assertIn('-T', args)
                with patch.dict(os.environ, HOME=tmp):
                    return original(['sh', '-c', args[-1]], **kw)
            with (home/'local').open('w+b') as stream, patch.object(wizard, 'checked', transport):
                stream.write(blob); stream.seek(0)
                with self.assertRaisesRegex(RuntimeError, 'operator declined'):
                    conn.worker('apply', {}, stream=stream)
            self.assertEqual(seen, ['stage', 'apply', 'unstage'])
            self.assertEqual(list(home.glob('.collector-deploy-*')), [])

    def test_offline_preview_never_starts_ssh_or_touches_identity(self):
        with tempfile.TemporaryDirectory() as tmp:
            key = Path(tmp)/'missing'/'id'
            with patch.object(wizard.Connection,'login',side_effect=AssertionError), redirect_stdout(io.StringIO()):
                wizard.main(['--mode','install','--robot-id','999','--host','::1','--user','demo','--port','22',
                             '--identity',str(key),'--dry-run'])
            self.assertFalse(key.parent.exists())
        for host in ('-oX', 'x;touch', 'https://robot', '192.168.1.999'):
            with self.assertRaises(ValueError): wizard.host_name(host)

    def test_address_defaults_ipv6_and_conflicting_flags(self):
        self.assertEqual(wizard.endpoint('192.168.48.177'),('192.168.48.177','ubuntu','22'))
        self.assertEqual(wizard.endpoint('user@[fd00::1]:2222'),('fd00::1','user','2222'))
        for addr in ('root@host', 'host:70000', 'https://host', 'user@host:notaport', 'x@a@b'):
            with self.assertRaises(ValueError): wizard.endpoint(addr)
        with self.assertRaises(ValueError): wizard.endpoint('operator@host','other')


if __name__ == '__main__':
    unittest.main()
