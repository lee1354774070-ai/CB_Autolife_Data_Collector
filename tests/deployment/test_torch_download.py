"""Network route policy and integrity tests. Never contact a public package host."""
from contextlib import redirect_stdout
from dataclasses import replace
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
from threading import Thread
import unittest
from unittest.mock import Mock, patch
from urllib.error import URLError
from urllib.request import Request, urlopen
import venv

from scripts import torch_download as td
from scripts.deploy_gpu import CUDA_WHEEL, TORCH, VISION
from tests.deployment.test_clone_dependencies import wheel as fixture_wheel


BODY = b'PK\x03\x04' + b'x' * td.SAMPLE_BYTES
W = td.Wheel('torch-2.7.1+cpu-py3-none-any.whl', len(BODY), hashlib.sha256(BODY).hexdigest(),
             'https://official.invalid/', 'https://mirror.nju.edu.cn/')


class Response(io.BytesIO):
    def __init__(self, body=BODY, status=200, content_range=None):
        super().__init__(body)
        self.status = status
        self.headers = {'Content-Range': content_range} if content_range else {}
        self.used = 0

    def read1(self, limit):
        result = super().read1(limit)
        self.used += len(result)
        return result


class TorchDownloadTests(unittest.TestCase):
    def setUp(self):
        log = redirect_stdout(io.StringIO())
        log.__enter__(); self.addCleanup(log.__exit__,None,None,None)
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_release_pins_both_platforms_and_domestic_dependency_routes(self):
        for flavor in ('cpu', CUDA_WHEEL):
            pins = [f'torch=={TORCH}+{flavor}',f'torchvision=={VISION}+{flavor}']
            ws = td.wheels_for(flavor,pins)
            self.assertTrue(set(pins) <= {w.pin for w in ws})
            self.assertFalse(any(w.pin.startswith('torchaudio==') for w in ws))
            ws = td.wheels_for(flavor,[*pins,f'torchaudio=={TORCH}+{flavor}'])
            self.assertEqual(len(ws),len({w.file for w in ws}))
            for w in ws:
                self.assertRegex(w.sha256,r'^[0-9a-f]{64}$')
                self.assertGreater(w.size,0)
                self.assertIn('.nju.edu.cn/',w.url('nju'))
                self.assertNotIn('+',w.url('official'))
            if flavor == CUDA_WHEEL:
                self.assertEqual(sum(w.pin.startswith('nvidia-') for w in ws),14)
                self.assertIn('/pypi/web/packages/',next(w for w in ws if w.pin.startswith('triton==')).url('nju'))
        with self.assertRaisesRegex(ValueError,'pins have changed'):
            td.wheels_for('cpu',['torch==999+cpu'])

    def test_route_choice_prefers_official_on_a_tie_or_inconclusive_probes(self):
        for rates, expected in [((100,90),'official'), ((100,125),'official'), ((100,126),'nju'),
                                ((None,20),'nju'), ((20,None),'official'), ((None,None),'official')]:
            with self.subTest(rates=rates), patch.object(td,'sample',side_effect=lambda _,r: rates[td.ROUTES.index(r)]):
                order = td.route_order(W)
                self.assertEqual((order[0], set(order)),(expected,set(td.ROUTES)))

    def test_sample_scores_only_bounded_real_wheel_bytes(self):
        limit = td.SAMPLE_BYTES
        for reply, valid in ((Response(),True), (Response(BODY[:limit],206,f'bytes 0-{limit-1}/{W.size}'),True),
                             (Response(b'<html>'*10000),False), (Response(BODY,206,'bytes 8-20/21'),False),
                             (Response(BODY[:65536],206,f'bytes 0-{limit-1}/{W.size}'),False)):
            with self.subTest(valid=valid), patch.object(td,'request',return_value=reply):
                self.assertEqual(bool(td.sample(W,'nju')),valid)
                self.assertLessEqual(reply.used,limit)
        with patch.object(td,'request',side_effect=TimeoutError):
            self.assertIsNone(td.sample(W,'nju'))

    def test_no_tls_downgrade_or_offshore_redirect_scored_as_chinese(self):
        with self.assertRaisesRegex(td.Unavailable,'HTTPS'):
            td.HTTPSRedirects().redirect_request(None,None,302,'',{},'http://insecure.invalid/file')
        response = Mock(geturl=lambda:'https://download-r2.pytorch.org/elsewhere')
        with patch.object(td,'build_opener',return_value=Mock(open=Mock(return_value=response))):
            with self.assertRaisesRegex(td.Unavailable,'redirected'): td.request(W,'nju',100)
        response.close.assert_called_once()

    def test_transfer_retries_only_transport_errors_and_never_installs_unverified_bytes(self):
        for first in (URLError('404'), Response(BODY[:-10])):
            with patch.object(td,'request',side_effect=[first,Response()]) as get:
                path = td.download(W,('nju','official'),self.root)
                self.assertEqual(path.read_bytes(),BODY)
                self.assertEqual([call.args[1] for call in get.call_args_list],['nju','official'])
                path.unlink()
        for invalid, message in ((BODY[:-1]+b'z','SHA-256'),(BODY+b'z','size')):
            with patch.object(td,'request',return_value=Response(invalid)) as get:
                with self.assertRaisesRegex(ValueError,message): td.download(W,td.ROUTES,self.root)
                get.assert_called_once()
                self.assertFalse((self.root/W.file).exists())
        with patch.object(td,'request',side_effect=[TimeoutError('timed out'),URLError('404')]):
            with self.assertRaisesRegex(RuntimeError,'official:.*nju:'):
                td.download(W,td.ROUTES,self.root)
        with patch.object(td,'receive',side_effect=OSError('No space left')) as get:
            with self.assertRaisesRegex(OSError,'space'): td.download(W,td.ROUTES,self.root)
            get.assert_called_once()

    def test_no_probe_for_satisfied_packages_or_local_only_pip(self):
        for installed, config in [('2.7.1+cpu',''),('2.6','install.no-index=\'true\''),('2.6',":env:.no-index='1'")]:
            with patch.object(td.metadata,'version',return_value=installed), patch.object(subprocess,'check_output',return_value=config) as read:
                state = td.missing_in_target([W.pin])
                if installed == '2.7.1+cpu': read.assert_not_called()
            cmd = ['pip','install',W.pin]
            with patch.object(subprocess,'check_output',return_value=json.dumps(state)), patch.object(td,'request',side_effect=AssertionError):
                runner = Mock()
                td.install(self.root/'env',cmd,'cpu',{},runner)
                if state is None:
                    runner.assert_called_once_with(cmd,env={})
                else:
                    runner.assert_not_called()
        with patch.object(td.metadata,'version',return_value='2.6'), patch.object(subprocess,'check_output',return_value="global.no-index='invalid'"):
            with self.assertRaisesRegex(ValueError,'refusing public'): td.missing_in_target([W.pin])
        with patch.object(subprocess,'check_output',return_value=json.dumps([W.pin])), patch.object(td,'request',side_effect=AssertionError), \
                patch.object(td.shutil,'disk_usage',return_value=Mock(free=1)):
            with self.assertRaisesRegex(RuntimeError,'Insufficient space'):
                td.install(self.root/'env',cmd,'cpu',{},Mock(side_effect=AssertionError('pip should not run')))

    def test_bad_second_wheel_cleans_staging_without_running_pip(self):
        bad = replace(W,file=W.file.replace('torch-','torchvision-'),sha256='0'*64)
        with patch.object(td,'wheels_for',return_value=[W,bad]), patch.object(td,'route_order',return_value=td.ROUTES), \
             patch.object(subprocess,'check_output',return_value=json.dumps([W.pin,bad.pin])), \
             patch.object(td,'request',side_effect=lambda *_: Response()):
            with self.assertRaisesRegex(ValueError,'SHA-256'):
                td.install(self.root/'env',['pip','install',W.pin,bad.pin],'cpu',{},
                           Mock(side_effect=AssertionError('unchecked bytes must not reach pip')))
        self.assertEqual(list(self.root.iterdir()),[])

    def test_real_pip_installs_hashed_loopback_wheel_and_skips_download_on_rerun(self):
        prefix = self.root/'private-env'
        venv.EnvBuilder(with_pip=True).create(prefix)
        py = prefix/'bin/python'
        fixture_wheel(self.root,W.pin)
        payload = (self.root/W.file).read_bytes()
        fixture = replace(W, size=len(payload),sha256=hashlib.sha256(payload).hexdigest())
        seen = []
        class Handler(BaseHTTPRequestHandler):
            def log_message(self,*args): pass
            def do_GET(self):
                seen.append((self.path,self.headers.get('Range')))
                self.send_response(200)  # A real server that ignores Range.
                self.send_header('Content-Length',str(len(payload)))
                self.end_headers(); self.wfile.write(payload)
        server = ThreadingHTTPServer(('127.0.0.1',0),Handler)
        thread = Thread(target=server.serve_forever,daemon=True); thread.start()
        self.addCleanup(server.server_close); self.addCleanup(thread.join); self.addCleanup(server.shutdown)
        def local(_wheel, route, count=0):
            url = f'http://127.0.0.1:{server.server_port}/{route}'
            return urlopen(Request(url,headers={'Range':f'bytes=0-{count-1}'} if count else {}),timeout=2)
        env = {k:v for k,v in os.environ.items() if not k.startswith('PIP_')}
        env.update(PIP_CONFIG_FILE=os.devnull, PIP_DISABLE_PIP_VERSION_CHECK='1')
        cmd = [py,'-I','-m','pip','install',W.pin,'--index-url',f'http://127.0.0.1:{server.server_port}/simple']
        stage = []
        def install_wheel(cmd, *, env):
            staged = cmd[cmd.index('--find-links')+1]
            stage.append(staged)
            self.assertTrue((staged/W.file).is_file())
            self.assertIn('--require-hashes',cmd)
            self.assertIn('--no-index',cmd)
            subprocess.run(cmd,env=env,check=True,capture_output=True)
        with patch.object(td,'wheels_for',return_value=[fixture]), patch.object(td,'request',side_effect=local):
            td.install(prefix,cmd,'cpu',env,install_wheel)
            self.assertEqual(len(stage),1)
            self.assertFalse(stage[0].exists())
            self.assertCountEqual([p for p,r in seen if r],['/nju','/official'])
            self.assertEqual(sum(r is None for _,r in seen),1)
            with patch.object(td,'request',side_effect=AssertionError('second run must not touch the network')):
                td.install(prefix,cmd,'cpu',env,Mock(side_effect=AssertionError('already installed')))
        self.assertIn(W.pin,subprocess.check_output([py,'-I','-m','pip','freeze'],env=env,text=True).splitlines())
