"""Read literal site settings and atomically publish reviewed deployment changes."""
import contextlib
import ctypes
import hashlib
import os
from pathlib import Path
import re
import shlex
import stat
import sys
import tempfile

SETTINGS = Path(".config/autolife_collector/site.env")
RUNTIME = ("LEROBOT_PY", "JPEG_DECODER")
# Append-only order for the launcher's mapfile. Reading a site setting must
# not make it writable by the environment upgrader (which uses RUNTIME).
LAUNCH_RUNTIME = (*RUNTIME, "ROBOT_PY", "ROBOT_TYPE", "IMAGE_SOURCE")
LAUNCH_ASSIGNMENT = re.compile(rf"^\s*(?:export\s+)?(?:{'|'.join(LAUNCH_RUNTIME)})=")
FIELDS = {"ROBOT_ID", "ROBOT_TYPE", "ROS_DOMAIN_ID", "OUTPUT_BASE_DIR", "ROBOT_PY",
          "START_HAND_PRODUCER", "IMAGE_SOURCE", *RUNTIME}


def site(path, extra_fields=(), *, runtime_only=False):
    if not os.path.lexists(path):
        return {}, None
    if not path.is_file() or path.is_symlink():
        raise ValueError("Unsupported site.env file or symlink.")
    raw = path.read_bytes()
    found = {}
    for line in raw.decode().splitlines():
        if runtime_only and not LAUNCH_ASSIGNMENT.match(line):
            continue
        words = shlex.split(line, comments=True)
        if words[:1] == ["export"]:
            words = words[1:]
        if not words:
            continue
        if len(words) != 1 or not re.fullmatch(r"[A-Za-z_]\w*=.*", words[0]):
            raise ValueError("site.env must contain plain assignments/comments.")
        key, value = words[0].split("=", 1)
        if key in FIELDS or key in extra_fields:
            if key in found or any(c in value for c in '$`\r\n;'):
                raise ValueError(f"Duplicate or dynamic {key} in site.env; inspect the file.")
            found[key] = value
    return found, hashlib.sha256(raw).hexdigest()


def edit_settings(raw, changes, before):
    """Keep comments, unrelated entries, line endings and operator overrides intact."""
    if not changes.keys() <= {*RUNTIME, "OUTPUT_BASE_DIR"}:
        raise ValueError("Only verified recorder runtime fields and the selected recording directory can change.")
    text = raw.decode()
    newline = "\r\n" if "\r\n" in text else "\n"
    for key, value in changes.items():
        quoted = shlex.quote(value)
        if key not in before:
            text += ("" if not text or text.endswith("\n") else newline) + f"export {key}={quoted}{newline}"
            continue
        word = r"""(?:[^\s"'\\#]|\\.|'[^']*'|"(?:[^"\\]|\\.)*")*"""
        text, count = re.subn(rf"^([ \t]*(?:export[ \t]+)?{key}=){word}(?=[ \t]*(?:#|\r?$))",
                              lambda m: m[1] + quoted, text, flags=re.M)
        if count != 1:
            raise ValueError(f"Cannot safely edit the existing {key} assignment.")
    return text.encode()


def exchange(a, b):
    # Linux atomic exchange keeps the actual displaced file (not a stale copy)
    # available until activation succeeds, including an editor's concurrent rename.
    libc = ctypes.CDLL(None, use_errno=True)
    if not hasattr(libc, "renameat2"):
        raise OSError("Atomic site.env exchange is unavailable; original file retained.")
    if libc.renameat2(-100, os.fsencode(a), -100, os.fsencode(b), 2):
        n = ctypes.get_errno()
        raise OSError(n, os.strerror(n))


@contextlib.contextmanager
def site_guard(path, values, digest, changes=None):
    before, observed = site(path)
    if digest != observed:
        raise ValueError("site.env changed during deployment.")
    if digest and not changes:
        yield
        return
    with tempfile.TemporaryDirectory(dir=path.parent, prefix=".site-") as d:
        slot = Path(d) / "site"
        if digest:
            st = path.stat()
            if st.st_uid != os.geteuid() or st.st_nlink != 1 or st.st_mode & 0o022:
                raise ValueError("site.env must be an owned, non-shared file before changing deployment settings.")
            raw = edit_settings(path.read_bytes(), changes, before)
        else:
            raw = "".join(f"export {k}={shlex.quote(v)}\n" for k, v in values.items()).encode()
        with slot.open("xb") as out:
            os.fchmod(out.fileno(), stat.S_IMODE(st.st_mode) if digest else 0o600)
            out.write(raw)
            out.flush()
            os.fsync(out.fileno())
            identity = os.fstat(out.fileno())
        if digest:
            exchange(slot, path)
        else:
            os.link(slot, path)
        try:
            if digest and site(slot)[1] != digest:
                raise ValueError("site.env changed before activation.")
            yield
            if (not path.is_file() or path.is_symlink() or not os.path.samestat(identity, path.stat())
                    or path.read_bytes() != raw):
                raise ValueError("site.env changed during activation; inspect the current checkout and runtime.")
        except BaseException:
            if not path.is_symlink() and path.is_file() and os.path.samestat(identity, path.stat()) and path.read_bytes() == raw:
                if digest:
                    exchange(slot, path)
                else:
                    path.unlink()
            raise


if __name__ == "__main__":
    try:
        settings, _ = site(Path.home() / SETTINGS, runtime_only=True)
        print(*(settings.get(key, "") for key in LAUNCH_RUNTIME), sep="\n")
    except (OSError, ValueError) as exc:
        sys.exit(f"Cannot read Collector runtime: {exc}")
