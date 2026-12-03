"""Keep the publisher secret in a user-private file; POSIX enforces mode/owner."""

import os
from pathlib import Path
import secrets
import stat


def token_file(path, *, create=False):
    path = Path(path).expanduser()
    if create:
        path.parent.mkdir(parents=True, mode=0o700, exist_ok=True)
        try:
            fd = os.open(path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        except FileExistsError:
            pass
        else:
            with os.fdopen(fd, "w") as f:
                print(secrets.token_urlsafe(32), file=f)
    if path.is_symlink():
        raise ValueError("publisher token must not be a symlink")
    fd = os.open(path, os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0) | getattr(os, "O_NONBLOCK", 0))
    with os.fdopen(fd) as f:
        s = os.fstat(f.fileno())
        if not stat.S_ISREG(s.st_mode) or (
            os.name == "posix" and (s.st_uid != os.getuid() or s.st_mode & 0o077)
        ):
            raise ValueError("publisher token must be an owned, private regular file (0600)")
        token = f.read(256).strip()
    if not 32 <= len(token) <= 128 or not token.isascii():
        raise ValueError("invalid publisher token file")
    return token
