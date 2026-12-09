"""Robot download selection with fake site policies and loopback-only transport."""
import contextlib
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import os
from pathlib import Path
import ssl
import subprocess
import tarfile
import tempfile
from threading import Thread
import time
import unittest
from unittest.mock import patch

from scripts import conda_download as cd, setup_collector_env as setup


STOCK = dict(offline=False, override_channels_enabled=True, channel_alias=dict(
    scheme='https', location='conda.anaconda.org', name='', token=None, auth=None),
    channels=['conda-forge'], custom_channels={}, custom_multichannels={},
    allowlist_channels=[], denylist_channels=[], ssl_verify=True)
CREATE = ['/conda', 'create', '-y', '-p', '/env', 'python=3.12', 'pip']


class CondaRouteTests(unittest.TestCase):
    def test_effective_policy_fail_closed(self):
        with patch.object(cd.subprocess, 'check_output', return_value=json.dumps(STOCK)):
            self.assertTrue(cd.public_channel('/conda'))
        for override in (dict(offline=True), dict(channels=['defaults']), dict(channels=['conda-forge','internal']),
                         dict(channel_alias={'scheme':'https','location':'elsewhere'}), dict(ssl_verify=False),
                         dict(allowlist_channels=['conda-forge']), dict(denylist_channels=['private']),
                         dict(custom_channels={'conda-forge':'internal'}), dict(override_channels_enabled=False),
                         dict(custom_multichannels={'conda-forge':['internal']}), dict(proxy_servers={'https':'private'}),
                         dict(channel_settings=[{'channel':'*'}]), dict(mirrored_channels={'x':['y']})):
            with self.subTest(override=override), patch.object(cd.subprocess, 'check_output',
                    return_value=json.dumps(dict(STOCK,**override))), patch.object(cd,'sample',side_effect=AssertionError):
                self.assertIs(cd.for_create(CREATE, Path('/unused')), CREATE)
        for raw in ('{}', 'null', 'invalid JSON'):
            with patch.object(cd.subprocess,'check_output',return_value=raw):
                self.assertFalse(cd.public_channel('/conda'))
        with patch.object(cd,'public_channel',side_effect=AssertionError):
            for flag in ('--offline','--clone','-c','--channel','--override-channels'):
                cmd = [*CREATE,flag]
                self.assertIs(cd.for_create(cmd,Path('/unused')),cmd)
            with patch.dict(os.environ, {'LD_PRELOAD': '/site/policy.so'}):
                self.assertIs(cd.for_create(CREATE,Path('/unused')),CREATE)

    def test_probe_choice_uses_only_public_python_archive(self):
        with tempfile.TemporaryDirectory() as tmp:
            b=Path(tmp); meta=b/'conda-meta';meta.mkdir()
            p=meta/'python-3.14-build.json'; fn='python-3.14-build.conda'
            p.write_text(json.dumps(dict(name='python', fn=fn, url=f'{cd.UPSTREAM}/linux-64/{fn}')))
            self.assertEqual(cd.probe_file(b),('linux-64/'+fn,b'PK\x03\x04'))
            p.write_text(json.dumps(dict(name='python',fn=fn,url='https://private.invalid/'+fn)))
            self.assertEqual(cd.probe_file(b)[0],'linux-64/repodata.json.zst')

    def test_threshold_failure_and_no_persistent_changes(self):
        for a,b,mirror in [(4,5,False),(4,6,True),(None,2,True),(3,None,False),(None,None,False)]:
            rates={cd.UPSTREAM:a,cd.MIRROR:b}
            with self.subTest(a=a,b=b), patch.object(cd,'public_channel',return_value=True), \
                    patch.object(cd,'sample',side_effect=lambda url,*args: rates[url]):
                cmd=cd.for_create(CREATE,Path('/unused'))
                self.assertEqual(cmd,[*CREATE,'--override-channels','--channel',cd.MIRROR] if mirror else CREATE)
                self.assertNotIn('--channel',CREATE)

    @unittest.skipUnless(Path('/usr/bin/openssl').is_file() and Path('/usr/bin/curl').is_file(), 'requires system curl and openssl')
    def test_https_range_fast_mirror_and_rejected_html(self):
        with tempfile.TemporaryDirectory() as tmp, contextlib.ExitStack() as stack:
            root=Path(tmp); cert=root/'cert.pem'; key=root/'key.pem'
            native={k:v for k,v in os.environ.items() if k not in ('LD_LIBRARY_PATH','LD_PRELOAD')}
            subprocess.run(['/usr/bin/openssl','req','-x509','-newkey','rsa:2048','-nodes','-days','1',
                            '-subj','/CN=127.0.0.1','-addext','subjectAltName=IP:127.0.0.1',
                            '-keyout',key,'-out',cert],env=native,capture_output=True,check=True)
            body=b'\x28\xb5\x2f\xfd'+bytes(cd.SAMPLE_BYTES-4)
            requests=[]
            class Handler(BaseHTTPRequestHandler):
                def log_message(self,*args): pass
                def do_GET(self):
                    requests.append((self.path,self.headers.get('Range')))
                    upstream=self.path.startswith('/upstream/')
                    if upstream: time.sleep(.2)
                    payload=b'<html>login</html>' if self.path.startswith('/broken/') else body
                    self.send_response(206 if upstream else 200)  # Mirror may ignore Range.
                    self.send_header('Content-Length',str(len(payload)))
                    self.end_headers();self.wfile.write(payload)
            server=stack.enter_context(ThreadingHTTPServer(('127.0.0.1',0),Handler))
            ctx=ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER);ctx.load_cert_chain(cert,key)
            server.socket=ctx.wrap_socket(server.socket,server_side=True)
            thread=Thread(target=server.serve_forever,daemon=True);thread.start()
            stack.callback(thread.join);stack.callback(server.shutdown)
            url=f'https://127.0.0.1:{server.server_port}'
            stack.enter_context(patch.dict(os.environ,{'CURL_CA_BUNDLE':str(cert),'NO_PROXY':'127.0.0.1','no_proxy':'127.0.0.1'}))
            stack.enter_context(patch.object(cd,'public_channel',return_value=True))
            stack.enter_context(patch.object(cd,'UPSTREAM',url+'/upstream'))
            with patch.object(cd,'MIRROR',url+'/mirror'):
                self.assertEqual(cd.for_create(CREATE,root)[-1],url+'/mirror')
            with patch.object(cd,'MIRROR',url+'/broken'):
                self.assertIs(cd.for_create(CREATE,root),CREATE)
            self.assertEqual(len(requests),4)
            self.assertEqual({r for _,r in requests},{f'bytes=0-{cd.SAMPLE_BYTES-1}'})

    @unittest.skipUnless(os.getenv('COLLECTOR_TEST_CONDA'), 'set COLLECTOR_TEST_CONDA to a local Conda executable')
    def test_real_conda_solves_and_installs_from_selected_channel(self):
        # Conda gets a tiny synthetic Python/pip channel and its own HOME/cache.
        # Public network is blocked. Exercise real create, not a mocked Conda CLI.
        conda=Path(os.environ['COLLECTOR_TEST_CONDA']).resolve(strict=True)
        with tempfile.TemporaryDirectory() as tmp, contextlib.ExitStack() as stack:
            root=Path(tmp); chan=root/'channel'; linux=chan/'linux-64';linux.mkdir(parents=True)
            records={}
            for name,ver in [('python','3.12.16'),('pip','26')]:
                rec=dict(name=name,version=ver,build='0',build_number=0,subdir='linux-64',depends=[])
                path=linux/f'{name}-{ver}-0.tar.bz2'
                with tarfile.open(path,'w:bz2') as out:
                    for member,data in {'info/index.json':json.dumps(rec),'info/files':f'bin/{name}\n',
                                        'bin/'+name:'#!/bin/sh\nexit 0\n'}.items():
                        blob=data.encode();entry=tarfile.TarInfo(member);entry.size=len(blob);entry.mode=0o755
                        out.addfile(entry,io.BytesIO(blob))
                records[path.name]=dict(rec,sha256=hashlib.sha256(path.read_bytes()).hexdigest(),size=path.stat().st_size)
            for sub,pkgs in [('linux-64',records),('noarch',{})]:
                directory=chan/sub;directory.mkdir(exist_ok=True)
                for filename in ('current_repodata.json','repodata.json'):
                    (directory/filename).write_text(json.dumps({'info':{'subdir':sub},'packages':pkgs,'packages.conda':{}}))
            home=root/'home';home.mkdir();rc=home/'.condarc'
            rc.write_text('channels: [conda-forge]\n'); original=rc.read_bytes()
            env=dict(HOME=str(home),CONDARC=str(rc),CONDA_OFFLINE='false',CONDA_NO_PLUGINS='true',
                     CONDA_SOLVER='classic',CONDA_REGISTER_ENVS='false',CONDA_NUMBER_CHANNEL_NOTICES='0',
                     CONDA_PKGS_DIRS=str(root/'cache'))
            for k in ('HTTP_PROXY','HTTPS_PROXY','ALL_PROXY'):
                env[k]=env[k.lower()]='http://127.0.0.1:9'
            stack.enter_context(patch.dict(os.environ,env))
            stack.enter_context(patch.object(cd,'public_channel',return_value=True))
            stack.enter_context(patch.object(cd,'MIRROR',chan.as_uri()))
            stack.enter_context(patch.object(cd,'sample',side_effect=lambda c,*args: 10 if c==cd.MIRROR else 1))
            prefix=root/'private';cmd=setup.install_commands(conda,prefix,'cpu',None)[0]
            setup.create_environment(cmd,prefix)
            self.assertTrue((prefix/'bin/python').is_file())
            self.assertTrue(json.loads(next((prefix/'conda-meta').glob('python-*.json')).read_text())['url'].startswith(chan.as_uri()+'/'))
            self.assertEqual(rc.read_bytes(),original)
            self.assertNotIn('--override-channels',cmd)
