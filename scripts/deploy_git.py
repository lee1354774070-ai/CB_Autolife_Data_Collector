"""Exact release refs and fast-forward checks shared by both ends of a deployment."""
import os
import subprocess


ENTRYPOINTS = ("scripts/setup_collector_env.py", "start_lerobot_official_collect.sh")


def git(repo, *args, capture=True, input_text=None, nul=False):
    cmd = ["git", "-c", "core.hooksPath=/dev/null", "-c", "merge.autoStash=false",
           "-c", "submodule.recurse=false", "-C", repo, *args]
    if nul:
        return [os.fsdecode(s) for s in subprocess.check_output(cmd).split(b"\0") if s]
    if capture:
        return subprocess.check_output(cmd, text=True, input=input_text).rstrip("\n")
    return subprocess.run(cmd, check=True, text=True, input=input_text)


def head_ref(name):
    if not isinstance(name, str) or not name or name.startswith("-") or name in ("HEAD", "@"):
        raise ValueError("Invalid Git branch name.")
    ref = f"refs/heads/{name}"
    if subprocess.run(["git", "check-ref-format", ref], stdout=subprocess.DEVNULL).returncode:
        raise ValueError("Invalid Git branch name.")
    return ref


def check_source_ref(ref):
    if ref == "HEAD":
        return
    for prefix in ("refs/heads/", "refs/remotes/origin/"):
        if isinstance(ref, str) and ref.startswith(prefix):
            head_ref(ref[len(prefix):])
            return
    raise ValueError("Invalid bundle source; expected HEAD or an exact branch ref.")


def branch_refs(repo, *, include_origin=False):
    """Prefer the workstation's local branch over its cached origin counterpart."""
    scopes = ["refs/heads"] + (["refs/remotes/origin"] if include_origin else [])
    rows = git(repo, "for-each-ref", "--sort=refname", "--format=%(refname)%09%(objectname)%09%(symref)", *scopes)
    result = {}
    for line in rows.splitlines():
        ref, sha, symbolic = line.split("\t")
        if not symbolic:  # e.g. origin/HEAD is an alias, not a release branch.
            name = ref.removeprefix("refs/heads/") if ref.startswith("refs/heads/") else ref.removeprefix("refs/remotes/origin/")
            result.setdefault(name, (ref, sha))
    return result


def can_advance(repo, base, sha):
    return base is None or base == sha or subprocess.run(
        ["git", "-C", repo, "merge-base", "--is-ancestor", base, sha],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0


def has_entrypoints(repo, sha):
    """Check the committed tree, not the possibly different workstation checkout."""
    rows = git(repo, "ls-tree", "-r", sha, "--", *ENTRYPOINTS)
    regular = {row.partition("\t")[2] for row in rows.splitlines() if row.startswith(("100644 blob ", "100755 blob "))}
    return regular == set(ENTRYPOINTS)


def destination_tip(repo, old, name):
    """Read only the branch to be advanced. The branch being left may have private commits."""
    if name == "":
        if old and not old["branch"]:
            return old["sha"]
        raise ValueError("Only an already detached checkout may stay detached.")
    ref = head_ref(name)
    if old is None:
        return None
    uses = git(repo, "worktree", "list", "--porcelain", "-z").split("\0").count("branch " + ref)
    if uses > int(old["branch"] == name):
        raise ValueError(f"Branch {name!r} is checked out in another worktree.")
    return branch_refs(repo).get(name, (None, None))[1]


def rollback_ref(sha):
    return "refs/collector/rollback/" + sha


def remove_previous_branch(repo, old, current):
    """Delete only the reviewed local tip, never a newer tip or a checked-out branch."""
    name, previous = old["branch"], old["sha"]
    if not current["branch"] or not name or name == current["branch"]:
        raise ValueError("Refusing to remove the current branch or a detached HEAD.")
    if destination_tip(repo, current, name) != previous:
        raise ValueError("Previous robot branch changed; not removing it.")
    # Git applies these three ref operations as one transaction. The recovery
    # ref is not a branch; the old commit survives even if its history diverged.
    git(repo, "update-ref", "--no-deref", "--stdin",
        input_text=f"verify {head_ref(current['branch'])} {current['sha']}\n"
                   f"verify {rollback_ref(previous)} {previous}\n"
                   f"delete {head_ref(name)} {previous}\n")
