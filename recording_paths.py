"""Read-only preflight shared by the deployment wizard and recording entry points."""

from pathlib import Path
import json
import re
import subprocess
import sys


def data_root(env):
    """An explicit site path wins; a bare launch needs only the robot's home directory."""
    return Path(env.get("OUTPUT_BASE_DIR") or (Path(env.get("HOME") or Path.home()) / "collector_data"))


def mounts(path=None):
    cmd = ["findmnt", "--json", "--list", "-o", "TARGET,SOURCE,FSTYPE,MAJ:MIN,ID,FSROOT"]
    if path is not None:
        cmd += ["-T", str(path)]
    return json.loads(subprocess.check_output(cmd, text=True))["filesystems"]


def _factory_config(path):
    parts = [p.casefold() for p in Path(path).parts]
    vendor_tree = False
    for i, part in enumerate(parts):
        if (re.fullmatch(r"autolife[-_]configs?(?:[._-].+)?", part)
                or (vendor_tree and part in {"config", "configs", "configuration"})
                or (i and parts[i - 1] == ".config" and re.fullmatch(r"autolife(?:[-_].+)?", part))):
            return True
        vendor_tree |= bool(re.fullmatch(r"autolife(?:[-_]v?\d+(?:[._-]\d+)*)?", part))
    return False


def _reject(path):
    raise ValueError(f"原厂配置目录不能用于采集 / Factory configuration is not recording storage: {path}")


def guard_recording_paths(*paths, table=None):
    """Reject named config trees, symlinks into them and aliases of protected mount subtrees."""
    resolved = []
    for value in paths:
        path = Path(value).expanduser().absolute()
        real = path.resolve()
        if _factory_config(path) or _factory_config(real):
            _reject(path)
        resolved.append(real)

    try:
        table = mounts() if table is None else table
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        raise ValueError("无法核实挂载，不写入 / Cannot verify mounts; refusing to write.") from exc
    # FSROOT is the path *within* a filesystem. Device identity alone would
    # wrongly reject a valid data subtree beside a configuration bind mount.
    reserved = [(m["maj:min"], Path(m["fsroot"])) for m in table if _factory_config(m["target"])]
    for path in resolved:
        covering = [m for m in table if path.is_relative_to(m["target"])]
        if not covering:
            raise ValueError(f"找不到所属挂载 / No covering mount for {path}")
        deepest = max(len(Path(m["target"]).parts) for m in covering)
        for m in covering:
            target = Path(m["target"])
            if len(target.parts) != deepest:
                continue
            inside = Path(m["fsroot"]) / path.relative_to(target)
            if _factory_config(inside) or any(m["maj:min"] == dev and inside.is_relative_to(root)
                                              for dev, root in reserved):
                _reject(path)


if __name__ == "__main__":
    try:
        guard_recording_paths(*sys.argv[1:])
    except (OSError, ValueError) as exc:
        sys.exit(str(exc))
