"""Pick a temporary route for a fresh public conda-forge install, on the robot."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import re
import subprocess
import time


UPSTREAM = 'https://conda.anaconda.org/conda-forge'
MIRROR = 'https://mirrors.tuna.tsinghua.edu.cn/anaconda/cloud/conda-forge'
SAMPLE_BYTES = 256 * 1024
SECONDS = 5


def public_channel(conda):
    # Inspect effective site policy, not a guessed ~/.condarc. Never print the
    # config: custom channels, proxies and certificates can contain credentials.
    try:
        cfg = json.loads(subprocess.check_output([conda, 'config', '--show', '--json'],
                         text=True, stderr=subprocess.DEVNULL, timeout=10))
        alias = cfg['channel_alias']
        if isinstance(alias, dict):
            if any(alias.get(k) for k in ('auth', 'token', 'name', 'platform', 'package_filename')):
                return False
            alias = f"{alias['scheme']}://{alias['location']}"
        return (cfg['offline'] is False and cfg['override_channels_enabled'] is True
                and alias.rstrip('/') == 'https://conda.anaconda.org'
                and cfg['channels'] in (['conda-forge'], [UPSTREAM], [UPSTREAM + '/'])
                and 'conda-forge' not in cfg['custom_channels']
                and 'conda-forge' not in cfg['custom_multichannels']
                and not cfg['allowlist_channels'] and not cfg['denylist_channels']
                and cfg['ssl_verify'] is True
                and not any(cfg.get(k) for k in ('proxy_servers', 'client_ssl_cert', 'client_ssl_cert_key',
                                                 'mirrored_channels', 'use_index_cache'))
                and all(s.get('channel') == 'https://repo.anaconda.cloud/*'
                        for s in cfg.get('channel_settings', [])))
    except (OSError, ValueError, KeyError, TypeError, AttributeError, subprocess.SubprocessError):
        return False  # Unrecognized or unavailable policy: leave Conda in charge.


def probe_file(base: Path):
    # Prefer the same real public Python archive on both routes. Some base
    # installers omit its original URL; in that case use the public zstd index.
    for record in sorted((base / 'conda-meta').glob('python-*.json')):
        try:
            p = json.loads(record.read_bytes())
            name = p['fn']
            if (p['name'] == 'python' and re.fullmatch(r'python-3\.[A-Za-z0-9_.+-]+\.conda', name)
                    and p.get('url') == f'{UPSTREAM}/linux-64/{name}'):
                return 'linux-64/' + name, b'PK\x03\x04'
        except (KeyError, OSError, TypeError, ValueError):
            continue
    return 'linux-64/repodata.json.zst', b'\x28\xb5\x2f\xfd'


def sample(channel, path, magic):
    start = time.monotonic()
    # curl enforces a wall timeout including DNS/TLS/trickling responses.
    # Never follow a redirect to another mirror or score a captive portal.
    cmd = ['/usr/bin/curl', '--disable', '--silent', '--fail', '--proto', '=https', '--connect-timeout', '3',
           '--max-time', str(SECONDS), '--range', f'0-{SAMPLE_BYTES-1}', '--header', 'Accept-Encoding: identity',
           channel + '/' + path]
    # The system curl must load its own TLS libraries, not a sourced Conda/ROS
    # libssl. Keep the site's HTTPS proxy and CA settings.
    env = {k: v for k, v in os.environ.items() if k not in ('LD_LIBRARY_PATH', 'LD_PRELOAD')}
    try:
        with subprocess.Popen(cmd, env=env, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL) as proc:
            try:
                data = proc.stdout.read(SAMPLE_BYTES)
                if len(data) < SAMPLE_BYTES and (proc.wait() != 28 or len(data) < 16384):
                    return None
            finally:
                if proc.poll() is None:
                    proc.kill()  # A server can ignore Range; do not download the entire archive.
    except (OSError, subprocess.SubprocessError):
        return None
    return len(data) / max(time.monotonic() - start, .001) if data.startswith(magic) else None


def for_create(command, base):
    if any(arg in command for arg in ('--offline', '--clone', '--channel', '-c', '--override-channels')):
        return command
    if os.environ.get('LD_PRELOAD') or not public_channel(command[0]):
        print('Conda download route: keeping the configured site channels (no speed test).', flush=True)
        return command
    path, magic = probe_file(base)
    with ThreadPoolExecutor(max_workers=2) as pool:
        upstream, mirror = pool.map(lambda c: sample(c, path, magic), (UPSTREAM, MIRROR))
    faster = mirror is not None and (upstream is None or mirror > 1.25 * upstream)
    def rate(value):
        return f'{value / 2**20:.2f} MiB/s' if value is not None else 'no sample'
    print(f'Conda download route: {"Tsinghua" if faster else "upstream"} '
          f'(upstream: {rate(upstream)}, Tsinghua: {rate(mirror)}).', flush=True)
    return [*command, '--override-channels', '--channel', MIRROR] if faster else command
