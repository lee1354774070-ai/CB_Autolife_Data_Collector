"""Read optional wheel metadata in the private recorder Python, without importing the packages."""
import json
from importlib import metadata
from pathlib import Path
import subprocess
import sys
import sysconfig


BASE_ARROW = '25.0.0'
PATCH_ARROW = '25.0.1'


def select_profile(audio, streamlit, saved=None):
    # Streamlit declares different bounds across releases. Respect active PEP 508
    # markers (not its unrequested extras) and only allow these two tested pins.
    if saved is not None and not isinstance(saved, dict):
        raise ValueError('Invalid clone dependency receipt.')
    arrow, web = BASE_ARROW, None
    if streamlit is not None or saved and saved.get('streamlit') is not None:
        try:
            from packaging.requirements import Requirement
            from packaging.version import Version
        except ModuleNotFoundError:  # pip is present even in a minimal or interrupted clone.
            from pip._vendor.packaging.requirements import Requirement
            from pip._vendor.packaging.version import Version

        if streamlit is not None:
            web = str(Version(streamlit.version))
            requirements = [r for raw in streamlit.requires or () if (r := Requirement(raw)).name.lower() == 'pyarrow'
                            and (r.marker is None or r.marker.evaluate({'extra': ''}))]
            arrow = next((v for v in (BASE_ARROW, PATCH_ARROW)
                          if all(not r.url and r.specifier.contains(v) for r in requirements)), None)
            if arrow is None:
                raise ValueError(f'Streamlit {web}: neither supported PyArrow pin satisfies {requirements}.')
    current = dict(torchaudio=audio, streamlit=web, pyarrow=arrow)
    if saved is None:
        return current

    # pip can be interrupted after uninstalling the old wheel. Restore what we
    # planned, but never consume arbitrary requirements from an install receipt.
    if (set(saved) != set(current) or type(saved['torchaudio']) is not bool or
            saved['pyarrow'] not in (BASE_ARROW, PATCH_ARROW) or
            (saved['streamlit'] is None and saved['pyarrow'] != BASE_ARROW) or
            (saved['streamlit'] is not None and
             (not isinstance(saved['streamlit'], str) or str(Version(saved['streamlit'])) != saved['streamlit'])) or
            (audio and not saved['torchaudio']) or
            (web is not None and (web != saved['streamlit'] or arrow != saved['pyarrow']))):
        raise ValueError('采集环境与依赖记录不符 / Clone dependencies changed; not modifying the environment.')
    return saved


def inspect(prefix, saved=None):
    if (Path(sys.prefix).resolve() != prefix or
            any(not Path(sysconfig.get_path(key)).resolve().is_relative_to(prefix)
                for key in ('purelib', 'platlib', 'scripts'))):
        raise ValueError('当前解释器不属于采集副本 / Interpreter or package paths are outside the approved clone.')
    # --prefix/--no-user in the installer constrain the normal install scheme.
    # A separate target/root from pip.conf can redirect it; keep index/mirror
    # settings but fail closed on these destinations. Never print config secrets.
    config = subprocess.check_output([sys.executable, '-I', '-B', '-m', 'pip', 'config', 'list'], text=True)
    for line in config.splitlines():
        key, _, val = line.partition('=')
        if key in ('install.target', 'global.target', 'install.root', 'global.root') and val.strip("'\" "):
            raise ValueError(f'pip config {key} redirects installation; refusing to write outside the clone.')

    def owned(name):
        try:
            dist = metadata.distribution(name)
        except metadata.PackageNotFoundError:
            return None
        root = Path(dist.locate_file(''))
        for path in (root, root / name, *root.glob(f'{name}-*.dist-info')):
            if not path.resolve().is_relative_to(prefix):
                raise ValueError(f'{name} points outside the clone; refusing to change shared packages.')
        return dist

    for name in ('pip', 'torch', 'torchvision', 'pyarrow'):
        owned(name)
    return select_profile(owned('torchaudio') is not None, owned('streamlit'), saved)


if __name__ == '__main__':
    try:
        print(json.dumps(inspect(Path(sys.argv[1]).resolve(), json.loads(sys.argv[2]))))
    except (OSError, ValueError, TypeError, ImportError) as exc:
        sys.exit(f'依赖核验失败 / Clone dependency check failed: {exc}')
