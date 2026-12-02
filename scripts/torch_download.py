"""Select a route on the installing robot; only verified wheels reach pip."""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import hashlib
import http.client
from importlib import metadata
import json
import os
from pathlib import Path
import re
import shutil
import ssl
import subprocess
import sys
import tempfile
import time
from urllib.error import URLError
from urllib.parse import quote, urlsplit
from urllib.request import HTTPRedirectHandler, Request, build_opener

LOCK = Path(__file__).with_name('torch_wheels.json')
ROUTES = ('official', 'nju')
SAMPLE_BYTES = 512 * 1024
SAMPLE_SECONDS = 4


@dataclass(frozen=True)
class Wheel:
    file: str
    size: int
    sha256: str
    official: str
    nju: str

    @property
    def pin(self):
        name, version, _ = self.file.split('-', 2)
        return name.replace('_', '-') + '==' + version

    def url(self, route):
        return getattr(self, route).format(name=self.pin.split('==')[0]) + quote(self.file)


def wheels_for(flavor, pins):
    lock = json.loads(LOCK.read_text())
    wheels = [Wheel(f, n, sha, *lock['routes'][route]) for f, n, sha, route in lock[flavor]]
    primary = {w.pin for w in wheels if w.file.startswith(('torch-', 'torchvision-', 'torchaudio-'))}
    if not set(pins) <= primary or not pins:
        raise ValueError('Torch pins have changed; update the official wheel hashes before downloading.')
    return [w for w in wheels if w.pin not in primary or w.pin in pins]


def missing_in_target(pins):
    """Executed by the target Python, not the deployer's Python. No network."""
    missing = []
    for pin in pins:
        name, version = pin.split('==')
        try:
            if metadata.version(name) == version:
                continue
        except metadata.PackageNotFoundError:
            pass
        missing.append(pin)
    if not missing:
        return []
    # Never bypass a site's no-index policy with our own HTTPS client. Avoid
    # logging pip config: unrelated entries can contain mirror credentials.
    config = subprocess.check_output([sys.executable, '-I', '-B', '-m', 'pip', 'config', 'list'], text=True)
    for line in config.splitlines():
        key, _, value = line.partition('=')
        if key in ('global.no-index', 'install.no-index', 'download.no-index', ':env:.no-index'):
            flag = value.strip("'\" ").lower()
            if flag in ('1', 'true', 'yes', 'on'):
                return None
            if flag not in ('', '0', 'false', 'no', 'off'):
                raise ValueError('Invalid pip no-index setting; refusing public wheel probes.')
    return missing


class Unavailable(RuntimeError):
    """Only transport failures can retry the identical wheel on another route."""


ROUTE_ERRORS = (Unavailable, URLError, http.client.HTTPException, ConnectionError, TimeoutError, ssl.SSLError)


class HTTPSRedirects(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        if urlsplit(newurl).scheme != 'https':
            raise Unavailable('Refused a non-HTTPS download redirect.')
        return super().redirect_request(req, fp, code, msg, headers, newurl)


def request(wheel, route, count=0):
    url = wheel.url(route)
    if urlsplit(url).scheme != 'https':
        raise ValueError('Wheel routes require HTTPS.')
    headers = {'Accept-Encoding': 'identity', 'User-Agent': 'AutoLife-Collector-setup'}
    if count:
        headers['Range'] = f'bytes=0-{count-1}'
    # Keep certificate verification and the robot's HTTPS proxy settings.
    response = build_opener(HTTPSRedirects()).open(Request(url, headers=headers),
                                                  timeout=SAMPLE_SECONDS if count else 30)
    if route == 'nju' and not (urlsplit(response.geturl()).hostname or '').endswith('.nju.edu.cn'):
        response.close()
        raise Unavailable('NJU redirected away from its mirror.')
    return response


def sample(wheel, route):
    limit = min(SAMPLE_BYTES, wheel.size)
    start = time.monotonic()
    count, magic = 0, b''
    try:
        with request(wheel, route, limit) as response:
            if response.status == 206:
                if response.headers.get('Content-Range') != f'bytes 0-{limit-1}/{wheel.size}':
                    return None
            elif response.status != 200:
                return None
            # Some servers ignore Range. Still consume at most the sample,
            # and never score an HTML login/error page as a fast wheel.
            while count < limit and time.monotonic() - start < SAMPLE_SECONDS:
                block = response.read1(min(65536, limit - count))
                if not block:
                    return None  # Server ended the sample before the requested length.
                magic += block[:4-len(magic)]
                count += len(block)
    except ROUTE_ERRORS:
        return None
    if count >= min(32768, limit) and magic == b'PK\x03\x04':
        return count / max(time.monotonic() - start, 0.001)
    return None


def route_order(wheel):
    # Compare the same bytes from the same artifact. Time includes redirects
    # and TLS. A close race favors upstream; no IP geolocation or ICMP is used.
    with ThreadPoolExecutor(max_workers=2) as pool:
        upstream, mirror = pool.map(lambda route: sample(wheel, route), ROUTES)
    first = 'nju' if mirror and (not upstream or mirror > 1.25 * upstream) else 'official'
    def rate(n):
        return f'{n/2**20:.2f} MiB/s' if n else 'no sample'
    print(f'Torch download route: {first} (official: {rate(upstream)}, NJU: {rate(mirror)}).', flush=True)
    return (first, 'official' if first == 'nju' else 'nju')


def receive(wheel, route, out):
    digest = hashlib.sha256()
    received = 0
    last = time.monotonic()
    with request(wheel, route) as response:
        if response.status != 200 and not (response.status == 206 and
                response.headers.get('Content-Range') == f'bytes 0-{wheel.size-1}/{wheel.size}'):
            raise Unavailable(f'expected a complete wheel, got HTTP {response.status}')
        while True:
            block = response.read1(1024 * 1024)
            if not block:
                break
            received += len(block)
            if received > wheel.size:
                raise ValueError(f'Wrong size for {wheel.file} from {route}; refusing installation.')
            out.write(block)
            digest.update(block)
            now = time.monotonic()
            if now - last >= 20:
                print(f'  {wheel.pin}: {received/2**20:.0f}/{wheel.size/2**20:.0f} MiB', flush=True)
                last = now
    if received < wheel.size:
        raise Unavailable(f'incomplete download: {received}/{wheel.size} bytes')
    if digest.hexdigest() != wheel.sha256:
        raise ValueError(f'SHA-256 mismatch for {wheel.file} from {route}; refusing installation.')


def download(wheel, routes, directory):
    path = directory / wheel.file
    errors = []
    for route in routes:
        print(f'Downloading {wheel.pin} ({wheel.size/2**20:.1f} MiB) from {route} ...', flush=True)
        with path.open('xb') as out:
            try:
                receive(wheel, route, out)
            except ROUTE_ERRORS as exc:
                errors.append(f'{route}: {exc}')
            except BaseException:
                path.unlink()
                raise
            else:
                return path
        path.unlink()
        if len(errors) == 1:
            print(f'{errors[0]}; trying {routes[1]} for the same wheel.', flush=True)
    raise RuntimeError(f'Cannot download {wheel.pin}: ' + '; '.join(errors))


def install(prefix, command, flavor, env, run):
    """Only the first online pip command is routed. Receipts keep their original pins."""
    pins = [arg for arg in command if isinstance(arg, str) and re.match(r'^(torch|torchvision|torchaudio)==', arg)]
    wheels = wheels_for(flavor, pins)
    missing = json.loads(subprocess.check_output(
        [prefix/'bin/python', '-I', '-B', __file__, *[w.pin for w in wheels]], text=True, env=env))
    if missing is None:  # Respect local-only pip settings and its existing wheelhouse.
        run(command, env=env)
        return
    if not missing:  # The subsequent normal Collector pip pass resolves any small dependencies.
        return
    pending = [w for w in wheels if w.pin in missing]
    needed = sum(w.size for w in pending)
    if shutil.disk_usage(prefix.parent).free < needed:
        raise RuntimeError(f'Insufficient space on the Conda disk to stage {needed/2**30:.2f} GiB of Torch wheels.')
    routes = route_order(next((w for w in pending if w.file.startswith('torch-')), max(pending, key=lambda w: w.size)))
    # Stage on the Conda volume, not /tmp or the recording disk. Do not hand
    # anything to pip until all missing large wheels match the upstream hashes.
    with tempfile.TemporaryDirectory(dir=prefix.parent, prefix='.collector-wheels-') as tmp:
        directory = Path(tmp)
        for w in pending:
            download(w, routes, directory)
        hashes = directory/'requirements.txt'
        hashes.write_text(''.join(f'{w.pin} --hash=sha256:{w.sha256}\n' for w in pending))
        # Install by name, not by transient file URL (pip freeze stays portable).
        # Only this authenticated wheelhouse is eligible, even with a site pip.conf.
        args = command[:command.index(pins[0])]
        local_env = {k:v for k,v in env.items() if not k.startswith('PIP_')}
        local_env.update(PIP_CONFIG_FILE=os.devnull, PIP_NO_INPUT='1', PIP_DISABLE_PIP_VERSION_CHECK='1')
        run([*args, '--no-index', '--no-deps', '--only-binary=:all:', '--require-hashes',
             '--find-links', directory, '-r', hashes], env=local_env)


if __name__ == '__main__':
    try:
        print(json.dumps(missing_in_target(sys.argv[1:])))
    except (ValueError, OSError) as exc:
        sys.exit(f'ERROR: {exc}')
    except subprocess.CalledProcessError as exc:
        sys.exit(exc.returncode or 1)
