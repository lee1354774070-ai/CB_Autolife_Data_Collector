"""Robot-side stages of the workstation deployment wizard. No ROS nodes or motion."""
from __future__ import annotations

import base64
import contextlib
import fcntl
import hashlib
import json
import os
from pathlib import Path
import platform
import pwd
import re
import shlex
import shutil
import socket
import stat
import subprocess
import sys
import tempfile


REPO = "CB_Autolife_Data_Collector"
ORIGIN = "https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git"
ROS = Path("/opt/ros/jazzy/setup.bash")
ALSHM = Path("/dev/shm/alshm_camera_rgbd_head_rgbd")
PROC = Path("/proc")
SETTINGS = Path(".config/autolife_collector/site.env")
FIELDS = {"ROBOT_ID", "ROBOT_TYPE", "ROS_DOMAIN_ID", "OUTPUT_BASE_DIR", "LEROBOT_PY",
          "ROBOT_PY", "START_HAND_PRODUCER", "IMAGE_SOURCE"}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def output(*cmd):
    return subprocess.check_output(cmd, text=True).strip()


def git(repo, *args, capture=True):
    cmd = ["git", "-c", "core.hooksPath=/dev/null", "-c", "merge.autoStash=false", "-C", repo, *args]
    return output(*cmd) if capture else subprocess.run(cmd, check=True)


def idle(data=None):
    # Also find an orphaned save worker: a closed operator terminal is not proof of idleness.
    names = {b"record_lerobot_official.py", b"start_lerobot_official_collect.sh",
             b"vr_collector_control.py", b"background_saves.py"}
    dagger = (b"dagger/run.py", b"dagger/supervisor.py", b"dagger/runtime.py", b"dagger/stack.launch.py")
    dagger_suffixes = tuple(b"/" + d for d in dagger)
    for entry in PROC.glob("[0-9]*/cmdline"):
        try:
            args = entry.read_bytes().split(b"\0")[:10]
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        if any(b"\n" not in arg and (arg.rsplit(b"/", 1)[-1] in names or
               arg in dagger or arg.endswith(dagger_suffixes)) for arg in args):
            raise ValueError(f"Collection or DAgger is active (PID {entry.parent.name}); nothing will be stopped.")
    if data:
        for name in (".official_session.lock", ".dataset.collector.lock"):
            for lock in data.glob("*/" + name):
                try:
                    with lock.open("rb") as handle:
                        fcntl.flock(handle, fcntl.LOCK_SH | fcntl.LOCK_NB)
                except FileNotFoundError:
                    continue
                except BlockingIOError:
                    raise ValueError(f"Collection lock is busy: {lock}") from None


def checkout(path):
    if not os.path.lexists(path):
        return None
    require(not path.is_symlink() and (path / ".git").is_dir() and not (path / ".git").is_symlink(),
            f"Not a standalone robot checkout: {path}")
    require(Path(git(path, "rev-parse", "--show-toplevel")).resolve() == path.resolve(), "Wrong Git root.")
    require(not git(path, "status", "--porcelain", "--untracked-files=all"), "Robot checkout is dirty; preserve and review local work.")
    for marker in ("MERGE_HEAD", "CHERRY_PICK_HEAD", "REVERT_HEAD", "rebase-apply", "rebase-merge", "BISECT_START", "sequencer", "index.lock"):
        require(not (path / ".git" / marker).exists(), f"Unfinished Git operation: {marker}")
    branch = git(path, "branch", "--show-current")
    require(branch in ("", "main"), f"Refusing to update branch {branch!r}; only main or a pinned detached HEAD.")
    return {"sha": git(path, "rev-parse", "HEAD"), "branch": branch}


def site(path):
    """Never execute an operator-supplied shell file or return unrelated credentials."""
    if not os.path.lexists(path):
        return {}, None
    require(path.is_file() and not path.is_symlink(), "Unsupported site.env file or symlink.")
    raw = path.read_bytes()
    found = {}
    for line in raw.decode().splitlines():
        words = shlex.split(line, comments=True)
        if words[:1] == ["export"]:
            words = words[1:]
        if not words:
            continue
        require(len(words) == 1 and re.fullmatch(r"[A-Za-z_]\w*=.*", words[0]),
                "site.env must contain plain assignments/comments; review complex shell configuration manually.")
        key, value = words[0].split("=", 1)
        if key in FIELDS:
            require(key not in found and not any(c in value for c in '$`\r\n;'),
                    f"Duplicate or dynamic {key} in site.env; not overwriting it.")
            found[key] = value
    return found, hashlib.sha256(raw).hexdigest()


def absolute(value):
    require(isinstance(value, str) and Path(value).is_absolute() and
            not any(ord(c) < 32 or c in '$`;' for c in value), "Expected a literal absolute path on the robot.")
    return Path(value)


def identity(req):
    """Access-only verification also works during a recording, on old installations, or without Conda."""
    name = socket.gethostname()
    account = pwd.getpwuid(os.getuid()).pw_name
    require(account == req["user"] and os.getuid() != 0, "SSH account mismatch or root login; use a normal robot account.")
    require(re.fullmatch(r"[1-9][0-9]*", req["robot_id"]), "Invalid robot number.")
    suffix = re.search(r"-(\d+)$", name.split(".")[0])
    require(not suffix or suffix[1] == req["robot_id"], f"Hostname {name} disagrees with robot {req['robot_id']}.")
    return dict(host=name, user=account, home=str(Path.home()))


def inspect_host(req):
    who = identity(req)
    home = Path(who["home"])
    require(platform.system() == "Linux" and platform.machine() in ("x86_64", "AMD64") and ROS.is_file(),
            "Requires a vendor-provisioned Linux x86_64 robot with ROS 2 Jazzy.")
    idle()
    for parent in ((home / SETTINGS).parent.parent, (home / SETTINGS).parent):
        require(not parent.is_symlink(), f"Refusing to provision through a symlink: {parent}")
    settings, digest = site(home / SETTINGS)
    require(settings.get("ROBOT_ID", req["robot_id"]) == req["robot_id"], "Existing site.env belongs to a different robot.")
    candidates = [absolute(req["conda"])] if req.get("conda") else [
        shutil.which("conda"), *(home / d / "bin/conda" for d in ("miniconda3", "anaconda3", "miniforge3", "mambaforge"))]
    conda = next((Path(x) for x in candidates if x and Path(x).is_file() and os.access(x, os.X_OK)), None)
    require(conda, "Conda not found. Supply its remote absolute path or have the site provision Conda first.")
    base = absolute(output(conda, "info", "--base"))
    return dict(**who, code=checkout(home / REPO), site=settings,
                site_digest=digest, base=str(base), conda=str(conda), alshm=ALSHM.exists(),
                envs=sorted(p.parent.parent.name for p in (base / "envs").glob("*/bin/python") if p.is_file()),
                factory_python=str(base / "envs/robot_env/bin/python") if (base / "envs/robot_env/bin/python").is_file() else "")


def plan(req):
    host = inspect_host(req)
    require(req["mode"] in ("install", "upgrade") and re.fullmatch(r"[0-9a-f]{40}", req["sha"]), "Invalid deployment mode/revision.")
    old = host["code"]
    if req["mode"] == "install":
        require(not old or old["sha"] == req["sha"], "Different version already installed. Select upgrade.")
    else:
        require(old, "Nothing installed at the standard path. Select install.")
    require(req["model"] in ("s2", "s3") and re.fullmatch(r"0|[1-9][0-9]*", req["domain"]) and
            int(req["domain"]) <= 232, "Invalid model or ROS domain.")
    name = req["env_name"]
    require(re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", name), "Invalid Conda environment name.")
    require(req["backend"] in ("auto", "nvjpeg", "cpu") and req["camera"] in ("auto", "shm", "alshm", "ros"), "Unknown backend/source.")
    data = absolute(req["data"])
    require(data.is_dir() and os.access(data, os.W_OK | os.X_OK), "Data parent must already exist and be writable; no mount was created.")
    dest = Path(host["home"]) / REPO
    require(not data.resolve().is_relative_to(dest.resolve()), "Do not put collection data inside the checkout.")
    idle(data)
    prefix = Path(host["base"]) / "envs" / name
    py = prefix / "bin/python"
    require(not prefix.is_symlink(), "Symlink environment prefix not supported.")
    marker = prefix.parent / (".collector-setup-" + name + ".json")
    require(not marker.is_symlink() and (not marker.exists() or json.loads(marker.read_text()).get("status") == "ready"),
            "Previous environment install is incomplete. Inspect it; use the environment installer's guarded --resume if appropriate.")
    existing = py.is_file() and os.access(py, os.X_OK)
    require(not marker.exists() or existing, "Environment marked ready but its interpreter is missing; inspect it first.")
    require(existing or (not os.path.lexists(prefix) and req["mode"] == "install" and
            name not in {"base", "lerobot", "robot_env", "cuda_env"}), "Need a valid existing environment for upgrade, or a new unprotected name for install.")
    helper = req["helper"]
    if helper:
        require(absolute(helper).is_file() and os.access(helper, os.X_OK), "Factory helper Python is missing/not executable.")
    values = dict(ROBOT_ID=req["robot_id"], ROS_DOMAIN_ID=req["domain"], ROBOT_TYPE={"s2":"autolife_s1","s3":"autolife_s3"}[req["model"]],
                  OUTPUT_BASE_DIR=str(data), LEROBOT_PY=str(py))
    if host["site_digest"] is None:
        values["START_HAND_PRODUCER"] = "0"
    elif host["site"].get("START_HAND_PRODUCER"):
        # Never change whether a legacy site starts its own hand-camera producer.
        producer = host["site"]["START_HAND_PRODUCER"]
        require(producer in ("0", "1"), "Invalid START_HAND_PRODUCER in site.env; review it manually.")
        values["START_HAND_PRODUCER"] = producer
    if helper:
        values["ROBOT_PY"] = helper
    if req["camera"] != "auto":
        values["IMAGE_SOURCE"] = req["camera"]
    if host["site_digest"] is not None:
        differing = sorted(k for k in FIELDS if (host["site"].get(k) or None) != values.get(k))
        require(not differing, "site.env differs (" + ", ".join(differing) + "); not overwriting operator configuration.")
    use_sdk = req["camera"] == "alshm" or (req["camera"] == "auto" and host["alshm"])
    return dict(host=host["host"], user=host["user"], home=host["home"], dest=str(dest), old=old,
                site_digest=host["site_digest"], conda=host["conda"], settings=values, sdk=use_sdk,
                mount=output("findmnt", "-T", data, "-n", "-o", "TARGET,SOURCE,FSTYPE"),
                environment="check" if existing else "create")


def enroll(home, pub):
    parts = pub.split()
    require(len(parts) == 2 and re.fullmatch(r"(ssh-|ecdsa-|sk-)[A-Za-z0-9@._+-]+", parts[0]) and
            16 < len(base64.b64decode(parts[1], validate=True)) < 16384, "Invalid public key.")
    dot = home / ".ssh"
    require(not dot.is_symlink(), "Refusing symlink .ssh")
    dot.mkdir(mode=0o700, exist_ok=True)
    require(dot.stat().st_uid == os.getuid() and not dot.stat().st_mode & 0o022, "Check ownership/permissions of ~/.ssh.")
    path = dot / "authorized_keys"
    fd = os.open(path, os.O_RDWR | os.O_APPEND | os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
    with os.fdopen(fd, "a+b") as keys:
        st = os.fstat(fd)
        require(stat.S_ISREG(st.st_mode) and st.st_nlink == 1 and st.st_uid == os.getuid() and not st.st_mode & 0o022,
                "Unsafe authorized_keys file; check type, ownership, hard links and write permissions.")
        fcntl.flock(keys, fcntl.LOCK_EX)
        keys.seek(0)
        old = keys.read()
        # Even an entry with restrictions must not gain an unrestricted duplicate.
        if any(parts[1].encode() in line.split() for line in old.splitlines() if not line.lstrip().startswith(b"#")):
            return
        keys.write((b"\n" if old and not old.endswith(b"\n") else b"") + pub.encode() + b" collector-workstation\n")
        keys.flush()
        os.fsync(fd)


def check_candidate(repo, bundle, sha, old):
    repo.mkdir()
    git(repo, "init", "-q", "-b", "main", "--template=")
    git(repo, "fetch", "-q", "--no-tags", str(bundle), "HEAD")
    require(git(repo, "rev-parse", "FETCH_HEAD") == sha, "Bundle HEAD does not match the confirmed revision.")
    if old:
        git(repo, "merge-base", "--is-ancestor", old["sha"], sha)
    git(repo, "checkout", "-q", "-B", "main", sha)
    git(repo, "remote", "add", "origin", ORIGIN)
    require((repo / "scripts/setup_collector_env.py").is_file() and
            (repo / "start_lerobot_official_collect.sh").is_file(), "Not a supported Collector revision.")


def qualify(candidate, req, state):
    cmd = [sys.executable, "-B", str(candidate / "scripts/setup_collector_env.py"), "--conda", state["conda"],
           "--name", req["env_name"], "--backend", req["backend"]]
    if state["environment"] == "check":
        cmd.append("--check")
    elif req.get("clone"):
        cmd += ["--clone", req["clone"]]
    subprocess.run(cmd, check=True, cwd=candidate)
    subprocess.run(["bash", candidate / "start_lerobot_official_collect.sh", "--help"], cwd=candidate,
                   stdout=subprocess.DEVNULL, check=True)
    if state["sdk"]:
        py = state["settings"]["LEROBOT_PY"]
        subprocess.run(["bash", "-ec", 'source "$1"; export LD_LIBRARY_PATH="$2/lib:${LD_LIBRARY_PATH:-}"; exec "$3" -B -c "$4"',
                        "collector-sdk-check", str(ROS), str(Path(py).parents[1]), py,
                        "from autolife_robot_sdk.shm.catalog import open_camera_channel, robot_camera_channels"],
                       check=True)


@contextlib.contextmanager
def site_guard(path, values, digest):
    """Publish only a new site file; never rewrite or roll back an operator-owned file."""
    require(site(path)[1] == digest, "site.env changed during deployment.")
    if digest is not None:
        yield
        return
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix=".site-", mode="wb") as tmp:
        raw = "".join(f"export {k}={shlex.quote(v)}\n" for k, v in values.items()).encode()
        tmp.write(raw)
        tmp.flush()
        os.fsync(tmp.fileno())
        os.link(tmp.name, path)  # Fails instead of overwriting a concurrently created config.
        try:
            yield
        except BaseException:
            if path.is_file() and not path.is_symlink() and path.samefile(tmp.name) and path.read_bytes() == raw:
                path.unlink()
            raise


def apply_release(req, approved, stream):
    state = plan(req)
    require(state == approved, "Target changed since confirmation. Review a new plan.")
    home = Path(state["home"])
    settings = home / SETTINGS
    settings.parent.mkdir(parents=True, mode=0o700, exist_ok=True)
    lock = os.open(settings.parent / ".deploy.lock", os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    with os.fdopen(lock, "r+") as handle, tempfile.TemporaryDirectory(dir=home, prefix=".collector-deploy-") as tmp:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        bundle, candidate, dest = Path(tmp) / "release.bundle", Path(tmp) / "candidate", Path(state["dest"])
        with bundle.open("xb") as out:
            shutil.copyfileobj(stream, out, length=1024*1024)
        old, sha = state["old"], req["sha"]
        check_candidate(candidate, bundle, sha, old)
        idle(Path(req["data"]))
        qualify(candidate, req, state)
        idle(Path(req["data"]))
        require(checkout(dest) == old, "Checkout changed during validation; not activating.")
        require(output("findmnt", "-T", req["data"], "-n", "-o", "TARGET,SOURCE,FSTYPE") == state["mount"],
                "Data mount changed during validation.")
        with site_guard(settings, state["settings"], state["site_digest"]):
            if old is None:
                subprocess.run(["mv", "-nT", "--", candidate, dest], check=True)
                require(not candidate.exists(), "A checkout appeared during deployment; not replacing it.")
            elif old["sha"] != sha:
                git(dest, "fetch", "-q", "--no-tags", str(bundle), "HEAD")
                ref = "refs/collector/rollback/" + old["sha"]
                if not git(dest, "for-each-ref", "--format=%(objectname)", ref):
                    git(dest, "update-ref", ref, old["sha"], "0"*40)
                require(git(dest, "rev-parse", ref) == old["sha"], "Rollback reference conflict.")
                idle(Path(req["data"]))
                require(checkout(dest) == old, "Checkout changed during the fetch; not advancing HEAD.")
                git(dest, "merge", "--ff-only", "--no-overwrite-ignore", "--no-autostash", sha, capture=False)
                print("Previous commit retained at", ref, flush=True)
        require(git(dest, "rev-parse", "HEAD") == sha, "Final commit verification failed; inspect the checkout.")
        print(f"VERIFIED {state['host']}  {dest}  {sha}\nSite: {settings}\nPython: {state['settings']['LEROBOT_PY']}\n"
              "Environment/LeRobot synthetic round trip passed. Live streams, VR and DAgger motion NOT tested.", flush=True)


def main():
    phase, req = sys.argv[1], json.loads(sys.argv[2])
    os.environ.update(GIT_OPTIONAL_LOCKS="0", GIT_TERMINAL_PROMPT="0", PYTHONDONTWRITEBYTECODE="1")
    os.umask(0o077)
    if phase == "identity":
        print(json.dumps(identity(req)))
    elif phase == "inspect":
        print(json.dumps(inspect_host(req)))
    elif phase == "plan":
        print(json.dumps(plan(req)))
    elif phase == "enroll":
        current = identity(req) if req["mode"] == "connect" else plan(req)
        require(current == req["approved"], "Target changed before key enrollment.")
        enroll(Path.home(), req["pub"])
    elif phase == "apply":
        apply_release(req, req["approved"], sys.stdin.buffer)
    else:
        raise ValueError("Unknown deployment stage.")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, subprocess.SubprocessError) as exc:
        sys.exit(f"Deployment stopped: {exc}")
