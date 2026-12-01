"""Opt-in real Conda clone using one tiny package served exclusively on loopback."""
import contextlib
import functools
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import threading
import unittest
from unittest.mock import patch

from scripts import setup_collector_env as setup


@unittest.skipUnless(os.environ.get('COLLECTOR_TEST_CONDA'), 'set COLLECTOR_TEST_CONDA to a local Conda executable')
class RealCondaTests(unittest.TestCase):
    def test_cold_cache_requires_consent_then_warm_cache_needs_no_request(self):
        conda = str(Path(os.environ['COLLECTOR_TEST_CONDA']).resolve(strict=True))
        with tempfile.TemporaryDirectory() as tmp, contextlib.ExitStack() as stack:
            root = Path(tmp)
            archive = root / 'linux-64' / 'collector-fixture-1.0-0.tar.bz2'
            archive.parent.mkdir()
            with tarfile.open(archive, 'w:bz2') as out:
                for name, data in {
                    'info/index.json': json.dumps(dict(name='collector-fixture', version='1.0', build='0',
                                                       build_number=0, subdir='linux-64', depends=[])),
                    'info/files': 'bin/python\n', 'bin/python': '#!/bin/sh\nexit 0\n',
                }.items():
                    entry = tarfile.TarInfo(name)
                    entry.size, entry.mode = len(data.encode()), 0o755
                    out.addfile(entry, io.BytesIO(data.encode()))
            gets = []
            unavailable = False
            class Channel(SimpleHTTPRequestHandler):
                def log_message(self, *args):
                    pass

                def do_GET(self):
                    if self.path.endswith(archive.name):
                        gets.append(self.path)
                        if unavailable:
                            self.send_error(404)
                            return
                    super().do_GET()
            server = stack.enter_context(ThreadingHTTPServer(('127.0.0.1', 0), functools.partial(Channel, directory=tmp)))
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            stack.callback(thread.join)
            stack.callback(server.shutdown)
            url = f'http://127.0.0.1:{server.server_port}'
            home = root / 'home'
            home.mkdir()
            env = dict(HOME=str(home), CONDARC=str(root/'condarc'), CONDA_PKGS_DIRS=str(root/'seed-cache'),
                       CONDA_ENVS_PATH=str(root/'known-envs'), CONDA_SOLVER='classic', CONDA_NO_PLUGINS='true',
                       CONDA_OFFLINE='false', CONDA_NUMBER_CHANNEL_NOTICES='0', CONDA_REGISTER_ENVS='false')
            for key in ('HTTP_PROXY', 'HTTPS_PROXY', 'ALL_PROXY', 'NO_PROXY'):
                env[key] = env[key.lower()] = '127.0.0.1,localhost' if key == 'NO_PROXY' else 'http://127.0.0.1:9'
            stack.enter_context(patch.dict(os.environ, env))
            (root/'condarc').write_text(f'channels: [{url}]\ndefault_channels: []\n')
            manifest = root / 'explicit.txt'
            manifest.write_text(f'@EXPLICIT\n{url}/linux-64/{archive.name}\n')
            source = root / 'vendor'
            subprocess.run([conda, 'create', '-y', '-p', source, '--file', manifest], check=True, capture_output=True)
            (source/'vendor-sdk').write_text('untracked factory SDK')
            os.environ['CONDA_PKGS_DIRS'] = str(root/'clone-cache')
            n = len(gets)
            def consent(prompt):
                self.assertIn('download', prompt)
                self.assertEqual(len(gets), n)  # The failed offline attempt did not hit the server.
                return 'download'
            for name in ('cold', 'warm'):
                prefix = root / name
                cmd = setup.install_commands(conda, prefix, 'cpu', source)[0]
                with patch.object(sys.stdin, 'isatty', return_value=True), patch('builtins.input', side_effect=consent) as ask:
                    setup.create_environment(cmd, prefix, source)
                self.assertEqual(ask.call_count, int(name == 'cold'))
                self.assertEqual((prefix/'vendor-sdk').read_text(), 'untracked factory SDK')
                self.assertTrue((prefix/'conda-meta/history').is_file())
                self.assertEqual(len(gets), n + 1)
            os.environ['CONDA_PKGS_DIRS'] = str(root/'second-cold-cache')
            target = root/'interrupted'
            cmd = setup.install_commands(conda, target, 'cpu', source)[0]
            with patch.object(sys.stdin, 'isatty', return_value=True), patch('builtins.input', return_value='stop'):
                with self.assertRaisesRegex(RuntimeError, 'No clone download'):
                    setup.create_environment(cmd, target, source)
            self.assertEqual(len(gets), n + 1)
            self.assertFalse(target.exists())
            unavailable = True
            with patch.object(sys.stdin, 'isatty', return_value=True), patch('builtins.input', return_value='download'):
                with self.assertRaisesRegex(RuntimeError, 'channel access'):
                    setup.create_environment(cmd, target, source)
            self.assertGreater(len(gets), n + 1)  # Real 404, not a successful clone or a skipped test.
            self.assertFalse(target.exists())
            self.assertEqual((source/'vendor-sdk').read_text(), 'untracked factory SDK')
