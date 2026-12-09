"""Preserve robot-local work while changing a verified Collector checkout."""
from contextlib import contextmanager
import hashlib
import os
from pathlib import Path
import stat
import sys
import tempfile

if __package__:
    from .deploy_git import git
    from .deploy_site import exchange
else:  # Workstation streams these modules to older robots.
    from deploy_git import git
    from deploy_site import exchange


def changes(repo, *, untracked=False):
    return git(repo, "status", "--porcelain=v1", "-z", "--no-renames", "--ignore-submodules=none",
               "--untracked-files=" + ("normal" if untracked else "no"), nul=True)


def touched_tips(old, release):
    # A switch to an existing branch visits its current tip before fast-forwarding it.
    return dict.fromkeys(s for s in (release["base"], release["sha"]) if s and s != old["sha"])


def version(path):
    """Identify the exact small, ordinary file shown to the operator; never follow a link."""
    if path.parent.resolve() != path.parent:
        raise ValueError(f"Not archiving through a symlink: {str(path)!r}")
    with os.fdopen(os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW), "rb") as stream:
        st = os.fstat(stream.fileno())
        if (not stat.S_ISREG(st.st_mode) or st.st_nlink != 1 or st.st_uid != os.geteuid()
                or st.st_size > 16 * 1024**2):
            raise ValueError(f"Review this conflict manually (not a small owned regular file): {str(path)!r}")
        digest = hashlib.sha256()
        for chunk in iter(lambda: stream.read(256 * 1024), b""):
            digest.update(chunk)
        end = path.lstat()
        if not os.path.samestat(st, end) or (st.st_mode, st.st_size, st.st_mtime_ns) != (end.st_mode, end.st_size, end.st_mtime_ns):
            raise ValueError(f"Local file changed while inspecting it: {str(path)!r}")
        return st.st_dev, st.st_ino, st.st_mode, st.st_mtime_ns, digest.hexdigest()


def conflicts(repo, old, release):
    """Only paths touched by a release can conflict. Never enumerate or stash untracked datasets."""
    rows = changes(repo)
    if not rows:
        return {}
    incoming = {p for tip in touched_tips(old, release)
                for p in git(repo, "diff", "--no-renames", "--name-only", "-z", old["sha"], tip, "--", nul=True)}
    found = {}
    for row in rows:
        p = row[3:]
        if not any(p == q or p.startswith(q + "/") or q.startswith(p + "/") for q in incoming):
            continue
        if row[:2] != " M":
            raise ValueError(f"Incoming changes overlap {row[:2]} {p!r}. Preserve/commit staged changes, "
                             "deletions or type changes manually, then retry. Nothing will be discarded.")
        found[p] = version(repo / p)
    return found


def review(repo, old, release):
    found = conflicts(repo, old, release)
    if found:
        print("The release also changes these locally edited files:", flush=True)
        for p in found:
            print("  " + repr(p), flush=True)
        print("backup = save the exact local copies under ~/.collector-upgrade-backups/ and use the "
              "release versions. Unrelated files stay in place.", flush=True)
        try:
            answer = input("Back up these conflicts and continue? (backup/cancel) [cancel]: ")
        except EOFError:
            answer = ""
        if answer.strip().lower() != "backup":
            raise ValueError("Conflict backup not approved. Robot branch and local files were not changed.")
    return found


@contextmanager
def protected_worktree(repo, old, release, approved):
    if conflicts(repo, old, release) != approved:
        raise ValueError("Conflicting local edits changed after review; rerun the upgrade.")
    swapped = []
    try:
        if approved:
            root = repo.parent / ".collector-upgrade-backups"
            root.mkdir(mode=0o700, exist_ok=True)
            st = root.lstat()
            if not stat.S_ISDIR(st.st_mode) or st.st_uid != os.geteuid() or st.st_mode & 0o077:
                raise ValueError(f"Private backup directory required: {root}")
            backup = Path(tempfile.mkdtemp(prefix=old["sha"][:12] + "-", dir=root))
            # Index matches HEAD on these unstaged paths. Exchange moves the actual
            # operator-owned inode into the private archive, not a stale copy.
            git(repo, "--literal-pathspecs", "checkout-index", "--prefix=" + str(backup) + "/", "--", *approved)
            for name, expected in approved.items():
                live, saved = repo / name, backup / name
                pristine = version(saved)
                if version(live) != expected:
                    raise ValueError(f"Local edit changed after confirmation: {name!r}")
                exchange(live, saved)
                swapped.append((live, saved, pristine))
                if version(saved) != expected:
                    raise ValueError(f"Local edit changed during backup: {name!r}")
            print(f"Saved {len(swapped)} original file(s). Robot-local backup: {backup}", flush=True)
        # The actual switch/fast-forward uses --no-overwrite-ignore: Git must
        # still protect untracked files and racing changes when it updates the tree.
        yield
    except BaseException:
        if swapped and (git(repo, "rev-parse", "HEAD"), git(repo, "branch", "--show-current")) == (old["sha"], old["branch"]):
            for live, saved, pristine in reversed(swapped):
                try:
                    if version(live) != pristine:
                        raise ValueError("checkout file changed")
                    exchange(live, saved)
                    print(f"Restored local edit: {live}", flush=True)
                except (OSError, ValueError) as exc:
                    print(f"Not overwriting {live}: {exc}. Recover original from {saved}", file=sys.stderr)
        raise
