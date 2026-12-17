"""Robot-side deployment and a separate read-only ROS input check. No robot control."""
from __future__ import annotations

import base64
from contextlib import nullcontext
import fcntl
import hashlib
import json
import os
from pathlib import Path
import platform
import pwd
import re
import shutil
import socket
import stat
import subprocess
import sys
import tempfile

from recording_paths import guard_recording_paths, mounts
if __package__:
    from .deploy_env_state import PROTECTED, can_resume, install_target, package_access, prefix_id, private_python, receipt
    from .deploy_git import (branch_refs, can_advance, check_source_ref, destination_tip, git, has_entrypoints,
                             remove_previous_branch, rollback_ref)
    from . import deploy_gpu as gpu
    from . import deploy_worktree as worktree
    from . import deploy_host as host_setup
    from . import hand_sensor_ports as wrists
    from .deploy_site import FIELDS, RUNTIME, SETTINGS, site, site_guard
else:
    from deploy_env_state import PROTECTED, can_resume, install_target, package_access, prefix_id, private_python, receipt
    from deploy_git import (branch_refs, can_advance, check_source_ref, destination_tip, git, has_entrypoints,
                            remove_previous_branch, rollback_ref)
    import deploy_gpu as gpu
    import deploy_worktree as worktree
    import deploy_host as host_setup
    import hand_sensor_ports as wrists
    from deploy_site import FIELDS, RUNTIME, SETTINGS, site, site_guard


REPO = "CB_Autolife_Data_Collector"
ORIGIN = "https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git"
ROS = Path("/opt/ros/jazzy/setup.bash")
ALSHM = Path("/dev/shm/alshm_camera_rgbd_head_rgbd")
LEGACY = Path("/dev/shm/camera_metadata_struct_rgbd_head_color")
PROC = Path("/proc")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def idle(*roots):
    # Also find an orphaned save worker: a closed operator terminal is not proof of idleness.
    names = {b"record_lerobot_official.py", b"start_lerobot_official_collect.sh",
             b"vr_collector_control.py", b"background_saves.py"}
    # Also recognize the outgoing release when upgrading an already installed robot.
    dagger = (b"dagger.host", b"dagger.session", b"dagger.v4.node", b"dagger/v4/stack.launch.py",
              b"dagger/run.py", b"dagger/supervisor.py", b"dagger/runtime.py", b"dagger/stack.launch.py")
    dagger_suffixes = tuple(b"/" + d for d in dagger)
    for entry in PROC.glob("[0-9]*/cmdline"):
        try:
            args = entry.read_bytes().split(b"\0")[:10]
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        if any(b"\n" not in arg and (arg.rsplit(b"/", 1)[-1] in names or
               arg in dagger or arg.endswith(dagger_suffixes)) for arg in args):
            raise ValueError(f"Collection or DAgger is active (PID {entry.parent.name}); nothing will be stopped.")
    # Switching directories must not hide a lock still held under the old root.
    for data in dict.fromkeys(Path(p) for p in roots if p and Path(p).is_absolute()):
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
    for marker in ("MERGE_HEAD", "CHERRY_PICK_HEAD", "REVERT_HEAD", "rebase-apply", "rebase-merge", "BISECT_START", "sequencer", "index.lock"):
        require(not (path / ".git" / marker).exists(), f"Unfinished Git operation: {marker}")
    require(not git(path, "ls-files", "--unmerged", "-z", nul=True), "Unresolved Git index; finish the merge first.")
    branch = git(path, "branch", "--show-current")
    return {"sha": git(path, "rev-parse", "HEAD"), "branch": branch}


def absolute(value):
    require(isinstance(value, str) and Path(value).is_absolute() and
            not any(ord(c) < 32 or c in '$`;' for c in value), "Expected a literal absolute path on the robot.")
    return Path(value)


def identity(req):
    """Access-only verification also works during a recording, on old installations, or without Conda."""
    name = socket.gethostname()
    account = pwd.getpwuid(os.getuid()).pw_name
    require(account == req["user"] and os.getuid() != 0, "SSH account mismatch or root login; use a normal robot account.")
    requested = req.get("robot_id")
    require(not requested or re.fullmatch(r"[1-9][0-9]{0,8}", requested), "Invalid robot number.")
    suffix = re.search(r"-(\d+)$", name.split(".")[0])
    require(not requested or not suffix or suffix[1] == requested,
            f"Hostname {name} disagrees with robot {requested}.")
    return dict(host=name, user=account, home=str(Path.home()), robot_id=requested or (suffix[1] if suffix else None))


def find_conda(req, home):
    candidates = [absolute(req["conda"])] if req.get("conda") else [
        shutil.which("conda"), *host_setup.conda_paths(home), Path("/opt/conda/bin/conda"), Path("/opt/miniconda3/bin/conda")]
    for p in dict.fromkeys(Path(x) for x in candidates if x):
        if p.is_file() and os.access(p, os.X_OK):
            try:
                base = absolute(subprocess.check_output([p, "info", "--base"], text=True, timeout=15,
                                                        stderr=subprocess.DEVNULL).strip())
                if base.is_dir():
                    return p, base
            except (OSError, ValueError, subprocess.SubprocessError):
                continue  # Do not overwrite an interrupted or unrelated base.
    return None, None


def inspect_host(req):
    who = identity(req)
    home = Path(who["home"])
    require(platform.system() == "Linux" and platform.machine() in ("x86_64", "AMD64"), "Requires a Linux x86_64 robot.")
    require(ROS.is_file(), "Host ROS 2 Jazzy setup is missing.")
    idle()
    for parent in ((home / SETTINGS).parent.parent, (home / SETTINGS).parent):
        require(not parent.is_symlink(), f"Refusing to provision through a symlink: {parent}")
    settings, digest = site(home / SETTINGS)
    require(settings.get("ROBOT_ID", req["robot_id"]) == req["robot_id"], "Existing site.env belongs to a different robot.")
    conda, base = find_conda(req, home)
    require(conda, "Conda not found.")
    repo = home / REPO
    old = checkout(repo)
    if old and req["mode"] == "install":
        require(not worktree.changes(repo, untracked=True), "Existing checkout has local changes. Select upgrade.")
    legacy_data = None
    if req["mode"] == "upgrade" and old and not settings.get("OUTPUT_BASE_DIR"):
        # Inspect only a committed literal fallback; never run the previous launcher.
        launch = git(repo, "show", "HEAD:start_lerobot_official_collect.sh")
        m = re.search(r'^OUTPUT_BASE_DIR="\$\{OUTPUT_BASE_DIR:-(\$\{HOME\}/|\$HOME/|/)([\w./-]+)\}"$', launch, re.M)
        if m:
            legacy_data = str((Path("/") if m[1] == "/" else home) / m[2])
    return dict(**who, code=old, site=settings, legacy_data=legacy_data,
                site_digest=digest, base=str(base), conda=str(conda), alshm=ALSHM.exists(), legacy=LEGACY.exists(),
                envs=sorted(p.parent.parent.name for p in (base / "envs").glob("*/bin/python") if p.is_file()))


def factory_settings():
    """Use only the known arm service's own process; never send its environment or credentials to the workstation."""
    keys = {"ROS_DOMAIN_ID", "ROBOT_TYPE", "ROBOT_ID", "DAGGER_ROBOT_PROFILE"}
    values = {k: os.environ[k] for k in keys if k in os.environ}
    try:
        pid = subprocess.check_output(["systemctl", "--user", "show", "arm-control-service.service",
                                       "--property=MainPID", "--value"], stderr=subprocess.DEVNULL, timeout=3, text=True).strip()
        if pid.isdecimal() and int(pid) > 1:
            for item in (PROC / pid / "environ").read_bytes().split(b"\0"):
                k, _, v = item.partition(b"=")
                if k.decode("ascii", "ignore") in keys:
                    values[k.decode("ascii")] = v.decode("ascii")
    except (OSError, UnicodeError, subprocess.SubprocessError):
        pass
    return values


def probe_python(path):
    """Bounded imports only: no ROS node, camera handles, device discovery, or package install."""
    path = absolute(path)
    result = dict(path=str(path), py312=False, helper=False, sdk=False,
                  cloneable=(path.parent.parent / "conda-meta/history").is_file())
    if not (path.is_file() and os.access(path, os.X_OK)):
        return result
    code = """import json, sys
def has(source):
    try: exec(source, {}); return True
    except Exception: return False
print(json.dumps(dict(py312=sys.version_info[:2]==(3,12),
    helper=has('import cv2, rclpy; from std_msgs.msg import String; from sensor_msgs.msg import Image'),
    sdk=has('from autolife_robot_sdk.shm.catalog import open_camera_channel, robot_camera_channels'))))
"""
    try:
        r = subprocess.run(["bash", "-ec", 'source "$1" >/dev/null; export LD_LIBRARY_PATH="$2/lib:${LD_LIBRARY_PATH:-}"; exec "$3" -B -s -c "$4"',
                            "collector-imports", str(ROS), str(path.parent.parent), str(path), code],
                           stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                           cwd="/", text=True, timeout=8, check=True)
        flags = json.loads(r.stdout.strip().splitlines()[-1])
        result.update({k:flags[k] is True for k in ("py312", "helper", "sdk")})
    except (ValueError, KeyError, IndexError, OSError, subprocess.SubprocessError):
        pass
    return result


def storage(value, home, *, allow_create=False, home_only=False, table=None):
    """Inspect the containing mount without creating a directory or confusing a mount name with a mount."""
    data = absolute(value)
    guard_recording_paths(data, table=mounts() if table is None else table)
    require(data == data.resolve(), "Use the canonical path without symlinks or '..'.")
    require(not data.is_relative_to(home / REPO), "Do not put collection data inside the checkout.")
    require(data not in (home, Path("/")) and not any(p.startswith(".") for p in data.parts)
            and (data.is_relative_to(home) or not any(data.is_relative_to(Path(p)) for p in
                 ("/dev", "/proc", "/sys", "/etc", "/run", "/usr", "/boot", "/tmp", "/var"))),
            "Choose a dedicated persistent data directory.")
    create = not data.exists()
    require(not create or allow_create, "Data parent must already exist.")
    anchor = data
    while not anchor.exists():
        anchor = anchor.parent
    require(anchor.is_dir() and os.access(anchor, os.W_OK | os.X_OK),
            "Directory must already exist and be writable (no sudo).")
    disk = mounts(anchor)[0]
    require(disk["fstype"] not in ("tmpfs","ramfs","squashfs","autofs","proc","sysfs","devtmpfs")
            and not os.statvfs(anchor).f_flag & os.ST_RDONLY, "Temporary or read-only filesystem.")
    home_mount = mounts(home)[0]
    local = disk["maj:min"] in {mounts("/")[0]["maj:min"], home_mount["maj:min"]}
    if home_only:
        require(data == home / "collector_data" and disk == home_mount and
                disk["fstype"] in {"ext2", "ext3", "ext4", "xfs", "btrfs", "f2fs", "zfs", "bcachefs"},
                "Default path is not on a verified local home filesystem; explicitly choose recording storage.")
    mount_name = any(re.fullmatch(r"nas(?:[0-9_-].*)?", part.lower()) for part in data.parts)
    require(not (local and (mount_name or data.is_relative_to(Path("/mnt")) or data.is_relative_to(Path("/media")))),
            "Possible missing mount; refusing to use this path on the system disk.")
    return dict(path=str(data), mount=disk, local=local, create=create, anchor=str(anchor))


def disk_choices(home):
    choices = []
    table = mounts()
    for mount in table:
        anchor = Path(mount["target"])
        traditional = any(anchor.is_relative_to(Path(p)) for p in ("/mnt", "/media", "/srv", "/data")) or anchor.is_relative_to(home)
        network = mount["fstype"] in {"nfs", "nfs4", "cifs", "smb3", "ceph", "fuse.sshfs"}
        if not traditional and not (network or re.fullmatch(r"/(?:nas|data|disk)[0-9_-]*", str(anchor))):
            continue
        if anchor.is_relative_to(Path("/home")) and not anchor.is_relative_to(home):
            continue
        try:
            choice = storage(str(anchor), home, table=table)
            if not choice["local"] and choice["mount"]["id"] == mount["id"]:
                choices.append(dict(choice, free_gib=shutil.disk_usage(anchor).free // 1024**3))
        except (OSError, ValueError, subprocess.SubprocessError):
            continue
    return sorted(choices, key=lambda candidate: candidate["path"])


def discover(req):
    host = inspect_host(req)
    if req["mode"] == "upgrade" and host["code"]:
        repo = Path(host["home"]) / REPO
        host["branches"] = {name: sha for name, (_, sha) in branch_refs(repo).items()}
        rows = worktree.changes(repo, untracked=True)
        host["local_work"] = dict(count=len(rows), examples=rows[:12])
    base, saved = Path(host["base"]), host["site"]
    names = ["robot_env_v3", "robot_env", req.get("env_name") or "collector", "lerobot"]
    if req["mode"] == "install" and not host["code"] and host["site_digest"] is None:
        dest = base / "envs" / "collector"
        host["install_target"] = install_target(dest)
        names.append(host["install_target"])
        # Never probe a partial interpreter as if it were a factory SDK or helper.
        host["envs"] = [n for n in host["envs"] if n not in names or
                        (receipt(dest.with_name(n)) or {}).get("status", "ready") == "ready"]
    paths = [saved.get("ROBOT_PY"), saved.get("LEROBOT_PY"),
             *(str(base/"envs"/n/"bin/python") for n in names if n in host["envs"]), "/usr/bin/python3"]
    return dict(host, factory=factory_settings(), conda_free_gib=shutil.disk_usage(base).free // 1024**3,
                interpreters=[probe_python(x) for x in dict.fromkeys(paths) if x])


def new_site(req, home):
    return req["mode"] == "install" and not any(os.path.lexists(home / p) for p in (REPO, SETTINGS))


def inspection(req):
    """Prefer the traditional host environment. Only bootstrap a fresh, identified factory layout."""
    who = identity(req)
    home = Path(who["home"])
    fresh = new_site(req, home)
    try:
        found = discover(req)
    except ValueError as exc:
        if str(exc) not in ("Host ROS 2 Jazzy setup is missing.", "Conda not found."):
            raise
        conda, _ = find_conda(req, home)
        if fresh and not (req.get("conda") and not conda):
            idle()
            layout = host_setup.factory(who["robot_id"])
            if layout:
                if conda and package_access(conda) == "offline":
                    raise ValueError("Host prerequisites are missing and the site is offline; not downloading.")
                config = host_setup.plan(home, layout, conda)
                require(config, "Host ROS or Conda files are inconsistent with installed packages; review the host.")
                host_setup.sdk_spec(layout)  # Fail before sudo or downloads for an unsupported SDK.
                return {"host_setup": config}
        if str(exc) == "Conda not found.":
            return {"needs_conda": True}
        raise
    if fresh and not any(p["sdk"] and p["cloneable"] and Path(p["path"]).parents[1].name in ("robot_env", "robot_env_v3")
                         for p in found["interpreters"]):
        try:
            layout = host_setup.factory(who["robot_id"])
        except host_setup.DockerUnavailable:
            if found["alshm"] and not any(p["sdk"] for p in found["interpreters"]):
                raise
            return found  # An unrelated/inaccessible local Docker is not a prerequisite on legacy sites.
        if layout:
            config = host_setup.plan(home, layout, found["conda"])
            if config:
                require(package_access(found["conda"]) != "offline", "Missing host prerequisites on an offline site.")
                host_setup.sdk_spec(layout)
                return {"host_setup": config}
            spec = host_setup.sdk_spec(layout)
            found.update(factory_layout=layout, factory_sdk=spec)
            domain = found["factory"].get("ROS_DOMAIN_ID")
            require(domain in (None, layout["domain"]), "Host and factory container ROS domains disagree.")
            found["factory"]["ROS_DOMAIN_ID"] = layout["domain"]
    return found


def prepare_host(req):
    who = identity(req)
    home = Path(who["home"])
    require(new_site(req, home), "Host bootstrap is only for a new installation.")
    fd = os.open(home, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        current = inspection(req).get("host_setup")
        require(current and current == req.get("approved_host"), "Host prerequisites or containers changed; review again.")
        idle()
        with tempfile.TemporaryDirectory(prefix=".collector-host-", dir=home) as tmp:
            host_setup.prepare(current, Path(tmp))
    finally:
        os.close(fd)


def gpu_environment(req, active, operation, sdk):
    """Keep a working decoder. Only a broken GPU package stack needs a private clone."""
    require(req["camera"] != "ros" or req["backend"] != "nvjpeg",
            "ROS images are already decoded; nvJPEG requires a SHM or ALSHM JPEG stream.")
    hardware = None if req["camera"] == "ros" else gpu.device(req["backend"])
    choice = dict(name=active.name, backend="nvjpeg" if hardware else "cpu", hardware=hardware,
                  operation=operation, clone=req.get("clone") or "", owner=req.get("recovery_for"), reason="")
    if not hardware:
        require(not req.get("missing_sdk"), "Existing recorder environment lacks the required camera SDK.")
        return choice
    if operation != "check":
        gpu.check_install_driver(hardware)
        return choice
    reason = gpu.probe_jpeg(active)
    if not reason and not req.get("missing_sdk"):
        return choice
    gpu.check_install_driver(hardware)
    # Prefer the current recorder's vendor packages. Never alter it, even if
    # named 'collector'. If necessary, clone a proven factory SDK prefix.
    source = None
    for p in dict.fromkeys((active, active.with_name("robot_env_v3"), active.with_name("robot_env"))):
        if p.is_symlink() or not (p / "conda-meta/history").is_file():
            continue
        info = probe_python(str(p / "bin/python"))
        if info["py312"] and (not sdk or info["sdk"]):
            source = p
            break
    require(source or not sdk, "No cloneable Python 3.12 environment with the required camera SDK; original environment unchanged.")
    prefix, action = gpu.repair_target(active, source)
    return dict(choice, name=prefix.name, operation=action, clone=str(source) if source else "",
                owner=str(active), reason=reason or "camera SDK missing from recorder Python")


def plan(req):
    host = inspect_host(req)
    require(req["mode"] in ("install", "upgrade") and re.fullmatch(r"[0-9a-f]{40}", req["sha"]), "Invalid deployment mode/revision.")
    old = host["code"]
    dest = Path(host["home"]) / REPO
    branch = req.get("target_branch", old["branch"] if old else "main")
    source = req.get("source_ref", "HEAD")
    check_source_ref(source)
    if req["mode"] == "install":
        require(not old or old["sha"] == req["sha"], "Different version already installed. Select upgrade.")
        require(source == "HEAD" and branch == (old["branch"] if old else "main") and branch in ("main", ""),
                "Select upgrade to choose an existing robot branch.")
    else:
        require(old, "Nothing installed at the standard path. Select install.")
        require("target_branch" in req or old["branch"] in ("main", ""), "Select the robot branch to upgrade.")
        if old["branch"] and old["branch"] != branch:
            require(destination_tip(dest, old, old["branch"]) == old["sha"], "Original robot branch changed.")
    release = dict(sha=req["sha"], ref=source, branch=branch, base=destination_tip(dest, old, branch))
    require(req["model"] in ("s2", "s3") and re.fullmatch(r"0|[1-9][0-9]*", req["domain"]) and
            int(req["domain"]) <= 232, "Invalid model or ROS domain.")
    name = req["env_name"]
    require(re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", name), "Invalid Conda environment name.")
    require(req["backend"] in ("auto", "nvjpeg", "cpu") and req["camera"] in ("auto", "shm", "alshm", "ros"), "Unknown backend/source.")
    home, data = Path(host["home"]), absolute(req["data"])
    saved_data = host["site"].get("OUTPUT_BASE_DIR")
    previous = saved_data or host.get("legacy_data")
    reviewed = "previous_data" in req and req.get("storage_expected") is not None
    require("previous_data" not in req or req["previous_data"] == previous,
            "Current recording directory changed since selection; review a new plan.")
    home_only = req.get("home_only") is True
    can_create = not previous or data == home / "collector_data" or (reviewed and str(data) != previous)
    disk = storage(str(data), home, allow_create=req.get("create_data") is True and can_create, home_only=home_only)
    require(not data.is_relative_to(Path(host["base"])), "Do not store data inside Conda.")
    require(not disk["local"] or req.get("allow_local") is True, "System disk requires explicit consent.")
    require(req.get("storage_expected", disk) == disk, "Data mount changed since selection.")
    change_data = host["site_digest"] is not None and saved_data != str(data)
    require(not change_data or reviewed, "Recording directory change requires a reviewed storage selection.")
    idle(data, previous)
    prefix = Path(host["base"]) / "envs" / name
    py = prefix / "bin/python"
    require(not prefix.is_symlink(), "Symlink environment prefix not supported.")
    record = receipt(prefix)
    if req.get("recovery_for"):
        original = prefix.parent / "collector"
        require(req["mode"] == "install" and not old and host["site_digest"] is None and
                str(original) == req["recovery_for"] and name != original.name and install_target(original) == name,
                "Recovery target changed; review a new plan.")
    resume = bool(record and record["status"] != "ready")
    if resume:
        require(req["mode"] == "install" and not old and host["site_digest"] is None and name not in PROTECTED and
                can_resume(prefix, record) and record["spec"].get("clone") == (req.get("clone") or None) and
                record.get("recovery_for") == req.get("recovery_for"),
                "Incomplete install or changed options; preserving the environment.")
    existing = py.is_file() and os.access(py, os.X_OK)
    require(not record or resume or existing, "Environment marked ready but its interpreter is missing.")
    require(resume or existing or (not os.path.lexists(prefix) and req["mode"] == "install" and name not in PROTECTED),
            "Need a valid existing environment for upgrade, or a new unprotected name for install.")
    helper = req["helper"]
    if helper:
        require(absolute(helper).is_file() and os.access(helper, os.X_OK), "Factory helper Python is missing/not executable.")
    values = dict(ROBOT_ID=req["robot_id"], ROS_DOMAIN_ID=req["domain"], ROBOT_TYPE=f"autolife_{req['model']}",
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
    if "JPEG_DECODER" in host["site"]:
        values["JPEG_DECODER"] = host["site"]["JPEG_DECODER"]
    if host["site_digest"] is not None:
        differing = sorted(k for k in FIELDS if k != "OUTPUT_BASE_DIR" and (k not in RUNTIME or k in host["site"]) and
                           (host["site"].get(k) or None) != values.get(k))
        require(not differing, "site.env differs (" + ", ".join(differing) + "); not overwriting operator configuration.")
    use_sdk = req["camera"] == "alshm" or (req["camera"] == "auto" and (host["alshm"] or req.get("expect_sdk") is True))
    operation = "resume" if resume else ("check" if existing else "create")
    container_sdk = req.get("container_sdk")
    if container_sdk:
        require(use_sdk and new_site(req, home) and not req.get("clone") and name not in PROTECTED,
                "Container SDK installation requires a private fresh-site recorder.")
        layout = host_setup.factory(req["robot_id"])
        require(layout and layout == req.get("factory_layout") and layout["domain"] == req["domain"]
                and host_setup.sdk_spec(layout) == container_sdk, "Factory identity, domain or SDK changed since inspection.")
        require(not existing or resume or (record and record["status"] == "ready" and private_python(prefix)
                and record.get("prefix_id") == prefix_id(prefix)), "Not installing a camera SDK in an unmanaged environment.")
    runtime = gpu_environment(dict(req, missing_sdk=False) if container_sdk else req, prefix, operation,
                              use_sdk and not container_sdk)
    selected = prefix.with_name(runtime["name"])
    values["LEROBOT_PY"] = str(selected / "bin/python")
    if runtime["hardware"]:
        values["JPEG_DECODER"] = "nvjpeg"
    elif req["backend"] == "cpu" and values.get("JPEG_DECODER") != "strict_cpu":
        values["JPEG_DECODER"] = "opencv"
    changes = {k:values[k] for k in RUNTIME if k in values and host["site"].get(k) != values[k]}
    if change_data:
        changes["OUTPUT_BASE_DIR"] = str(data)
    operation = runtime["operation"]
    if runtime["reason"]:
        record = receipt(selected)
    access = package_access(host["conda"]) if operation != "check" else None
    if access and runtime["hardware"]:
        require(shutil.disk_usage(selected.parent if selected.parent.exists() else Path(host["base"])).free >= gpu.GPU_SPACE_GIB * 1024**3,
                f"GPU environment needs at least {gpu.GPU_SPACE_GIB} GiB free on the Conda disk; existing environment unchanged.")
    return dict(host=host["host"], user=host["user"], home=host["home"], dest=str(dest), old=old, release=release, package_access=access,
                site_digest=host["site_digest"], conda=host["conda"], settings=values, sdk=use_sdk,
                storage=disk, previous_data=previous, wrist=wrists.preview(home) if req["model"] == "s3" else None,
                resume_digest=hashlib.sha256(json.dumps(record, sort_keys=True).encode()).hexdigest() if record else None,
                runtime=runtime, changes=changes if host["site_digest"] else {}, environment=operation,
                container_sdk=container_sdk, factory_layout=req.get("factory_layout") if container_sdk else None)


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


def check_candidate(repo, bundle, release):
    sha = release["sha"]
    repo.mkdir()
    git(repo, "init", "-q", "-b", "main", "--template=")
    git(repo, "fetch", "-q", "--no-tags", str(bundle), release["ref"])
    require(git(repo, "rev-parse", "FETCH_HEAD") == sha, "Bundle ref does not match the confirmed revision.")
    require(can_advance(repo, release["base"], sha), "Target branch cannot fast-forward to the confirmed revision.")
    require(has_entrypoints(repo, sha), "Not a supported Collector revision: missing deployment files.")
    git(repo, "checkout", "-q", "-B", "main", sha)
    git(repo, "remote", "add", "origin", ORIGIN)


def qualify(candidate, state):
    rt = state["runtime"]
    cmd = [sys.executable, "-B", str(candidate / "scripts/setup_collector_env.py"), "--conda", state["conda"],
           "--name", rt["name"], "--backend", rt["backend"]]
    if state["environment"] == "check":
        cmd.append("--check")
    else:
        cmd += ["--package-access", state["package_access"]]
        if rt["clone"]:
            cmd += ["--clone", rt["clone"]]
        if rt["owner"]:
            cmd += ["--recovery-for", rt["owner"]]
        if state["environment"] == "resume":
            cmd.append("--resume")
    env = dict(os.environ, CONDA_ALWAYS_COPY="true", PIP_NO_INPUT="1") if state["environment"] != "check" else None
    subprocess.run(cmd, check=True, cwd=candidate, env=env)
    if state.get("container_sdk"):
        prefix = Path(state["settings"]["LEROBOT_PY"]).parents[1]
        rec = receipt(prefix)
        require(rec and rec["status"] == "ready" and private_python(prefix) and rec.get("prefix_id") == prefix_id(prefix)
                and prefix.name not in PROTECTED, "SDK target is not the verified installer-owned recorder environment.")
        layout = host_setup.factory(state["settings"]["ROBOT_ID"])
        require(layout == state["factory_layout"], "Factory containers changed during qualification.")
        host_setup.install_sdk(prefix, layout, state["container_sdk"])
    if rt["reason"]:
        prefix = Path(state["settings"]["LEROBOT_PY"]).parents[1]
        require(gpu.repair_operation(prefix, receipt(prefix), rt["owner"], rt["clone"] or None) == "check",
                "Repaired environment is not the verified installer-owned prefix; previous runtime retained.")
        failure = gpu.probe_jpeg(prefix)
        require(not failure, f"Repaired environment failed real nvJPEG decoding: {failure}")
    subprocess.run(["bash", candidate / "start_lerobot_official_collect.sh", "--help"], cwd=candidate,
                   stdout=subprocess.DEVNULL, check=True)
    if state["sdk"]:
        py = state["settings"]["LEROBOT_PY"]
        subprocess.run(["bash", "-ec", 'source "$1"; export LD_LIBRARY_PATH="$2/lib:${LD_LIBRARY_PATH:-}"; exec "$3" -B -c "$4"',
                        "collector-sdk-check", str(ROS), str(Path(py).parents[1]), py,
                        "from autolife_robot_sdk.shm.catalog import open_camera_channel, robot_camera_channels"],
                       check=True)


def check_teleop(req, program):
    # Streaming the probe lets the workstation inspect older deployed releases
    # without installing code or sourcing operator-owned site.env as shell code.
    who = identity(req)
    home = Path(who["home"])
    repo = home / REPO
    require(checkout(repo), "No installed Collector checkout to check.")
    values, digest = site(home / SETTINGS, ("VR_INPUT_TOPIC", "COLLECT_CYCLONEDDS_URI", "CYCLONEDDS_URI", "RMW_IMPLEMENTATION"))
    require(digest and values.get("ROBOT_ID") == who["robot_id"], "Site settings missing or for a different robot.")
    domain = values.get("ROS_DOMAIN_ID", "")
    require(re.fullmatch(r"0|[1-9][0-9]{0,2}", domain) and int(domain) <= 232, "Invalid site ROS domain.")
    seconds = req.get("teleop_seconds", 5)
    require(type(seconds) is int and 1 <= seconds <= 30, "Duration must be 1-30 seconds.")
    py = absolute(values.get("LEROBOT_PY"))
    require(py.is_file() and os.access(py, os.X_OK), "Site recorder Python is not executable.")
    require(0 < len(program) <= 32768, "Invalid teleop probe length.")
    env = {k: v for k, v in os.environ.items() if k not in ("PYTHONHOME", "PYTHONPATH", "HG_DAGGER_ROBOT_ID")}
    env.update(ROBOT_ID=who["robot_id"], ROS_DOMAIN_ID=domain, PYTHONDONTWRITEBYTECODE="1")
    if values.get("VR_INPUT_TOPIC"):
        env["VR_INPUT_TOPIC"] = values["VR_INPUT_TOPIC"]
    env["PROBE_DDS"] = values.get("COLLECT_CYCLONEDDS_URI") or values.get("CYCLONEDDS_URI") or env.get("COLLECT_CYCLONEDDS_URI", "")
    env["PROBE_RMW"] = values.get("RMW_IMPLEMENTATION", "")
    # Same ROS setup and loopback discovery as the documented Collector shell.
    revision = git(repo, "rev-parse", "HEAD")
    setup = git(repo, "show", f"{revision}:scripts/source_ros_env.sh")
    with tempfile.TemporaryDirectory(prefix="collector-teleop-") as tmp:
        # Use only the installed commit's Python modules. Adding the working
        # directory would run unreviewed local overrides during a passive check.
        library = Path(tmp) / "release.zip"
        git(repo, "archive", "--format=zip", "-0", f"--output={library}", revision, "--", "*.py")
        probe = 'import sys; sys.path.insert(0, sys.argv.pop(1)); exec(compile(sys.argv.pop(1), "<teleop-check>", "exec"))'
        subprocess.run(["bash", "-ec", 'source /dev/stdin >/dev/null; export LD_LIBRARY_PATH="$1/lib:$LD_LIBRARY_PATH"; '
                        'if [ -n "$PROBE_DDS" ]; then export CYCLONEDDS_URI="$PROBE_DDS"; fi; '
                        'if [ -n "$PROBE_RMW" ]; then export RMW_IMPLEMENTATION="$PROBE_RMW"; fi; '
                        'shift; exec "$@"', "collector-teleop-check", py.parent.parent,
                        py, "-B", "-s", "-P", "-c", probe, str(library), program.decode(), "--robot-id", who["robot_id"],
                        "--domain", domain, "--seconds", str(seconds)],
                       cwd="/", env=env, input=setup.encode(), check=True, timeout=seconds + 10)


def activate_upgrade(dest, old, release, *roots):
    """Leave the old branch intact until final verification. Only fast-forward an existing destination."""
    branch, base, sha = release["branch"], release["base"], release["sha"]
    switching = branch != old["branch"]
    if not switching and sha == old["sha"]:
        return

    rollback = rollback_ref(old["sha"])
    if not git(dest, "for-each-ref", "--format=%(objectname)", rollback):
        git(dest, "update-ref", rollback, old["sha"], "0"*40)
    require(git(dest, "rev-parse", rollback) == old["sha"], "Rollback reference conflict.")
    idle(*roots)
    require(checkout(dest) == old and destination_tip(dest, old, branch) == base,
            "Robot checkout or destination branch changed; not activating.")
    switch = ("switch", "--no-guess", "--no-overwrite-ignore")
    if switching and base is None:
        # -c fails if another process created the branch; it never resets an existing ref.
        git(dest, *switch, "--no-track", "-c", branch, sha)
    else:
        if switching:
            git(dest, *switch, branch)
        intermediate = {"branch": branch, "sha": base}
        try:
            idle(*roots)
            require(checkout(dest) == intermediate and destination_tip(dest, intermediate, branch) == base,
                    "Destination changed before fast-forward.")
            if base != sha:
                git(dest, "merge", "--ff-only", "--no-overwrite-ignore", "--no-autostash", sha, capture=False)
        except BaseException:
            # A failed FF (e.g. an ignored file in its way) must not strand the
            # robot on the intermediate branch. Do not undo concurrent operator changes.
            if switching:
                try:
                    idle(*roots)
                    require(checkout(dest) == intermediate, "Checkout no longer matches the intermediate state.")
                    if old["branch"]:
                        require(destination_tip(dest, intermediate, old["branch"]) == old["sha"], "Original branch changed.")
                        git(dest, *switch, old["branch"])
                    else:
                        git(dest, *switch, "--detach", old["sha"])
                except (ValueError, OSError, subprocess.SubprocessError) as exc:
                    print(f"Original checkout not restored; inspect {dest}: {exc}", file=sys.stderr)
            raise
    print("Previous commit retained at", rollback, flush=True)


def check_cameras(req):
    who = identity(req)
    home = Path(who["home"])
    conf, _ = site(home / SETTINGS)
    require(conf.get("ROBOT_ID") == who["robot_id"] and conf.get("IMAGE_SOURCE") == "alshm",
            "No matching ALSHM site configuration.")
    idle(conf.get("OUTPUT_BASE_DIR"))
    py = absolute(conf.get("LEROBOT_PY"))
    script = home / REPO / "scripts/check_host_cameras.py"
    env = dict(os.environ, ROBOT_ID=who["robot_id"], ROS_DOMAIN_ID=conf["ROS_DOMAIN_ID"],
               JPEG_DECODER=conf.get("JPEG_DECODER", "auto"), OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1")
    subprocess.run(["bash", "-ec", 'source "$1"; export LD_LIBRARY_PATH="$2/lib:$LD_LIBRARY_PATH"; exec "$3" -B -s "$4"',
                    "collector-camera-check", ROS, py.parents[1], py, script], stdin=subprocess.DEVNULL, env=env,
                   cwd=script.parents[1], check=True, timeout=30)


def configure_wrists(state, roots):
    """Run only the reviewed helper, not an editable script in the robot checkout."""
    info = state["wrist"]
    require(info and info["action"] in ("install", "refresh")
            and state["settings"]["ROBOT_TYPE"] == "autolife_s3", "No applicable S3 wrist plan.")
    source = getattr(wrists, "__source__", None) or Path(wrists.__file__).read_text()
    committed = git(state["dest"], "show", state["release"]["sha"] + ":scripts/hand_sensor_ports.py")
    require(committed == source.rstrip("\n"), "Wrist helper differs from the confirmed release. Use a matching checkout.")
    idle(*roots)
    # Authenticate before the last idle check. Never leave a password prompt
    # between that check and the privileged helper's own topology verification.
    subprocess.run(["sudo", "-v"], check=True)
    idle(*roots)
    require(wrists.preview(Path(state["home"])) == info, "Wrist topology changed; review a new plan.")
    subprocess.run(["sudo", "-n", "--", "/usr/bin/python3", "-IBS", "-c", source, "--install",
                    *info["serials"], "--review", info["digest"]], check=True)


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
        old, release = state["old"], state["release"]
        sha, branch = release["sha"], release["branch"]
        check_candidate(candidate, bundle, release)
        overrides = {}
        if old:
            git(dest, "fetch", "-q", "--no-tags", str(bundle), release["ref"])
            require(git(dest, "rev-parse", "FETCH_HEAD") == sha, "Transferred ref changed.")
            overrides = worktree.review(dest, old, release)
        if state["runtime"]["reason"] and state["environment"] != "check":
            require((candidate / "scripts/deploy_gpu.py").is_file(),
                    "This release predates isolated GPU repair. Select main or another updated branch.")
        disk = state["storage"]
        path = Path(disk["path"])
        roots = (path, state["previous_data"])
        idle(*roots)
        require(storage(str(path), home, allow_create=disk["create"], home_only=req.get("home_only", False)) == disk,
                "Data mount changed before directory setup.")
        ready = dict(disk, create=False, anchor=str(path))
        if disk["create"]:
            # Create only the approved missing suffix, anchored to a verified open
            # directory. Never follow a new symlink or remove pre-existing data.
            anchor = Path(disk["anchor"])
            flags = os.O_DIRECTORY | os.O_NOFOLLOW | os.O_RDONLY
            parent = os.open(anchor, flags)
            try:
                for leaf in path.relative_to(anchor).parts:
                    dev = os.fstat(parent).st_dev
                    require(f"{os.major(dev)}:{os.minor(dev)}" == disk["mount"]["maj:min"]
                            and os.path.samestat(os.fstat(parent), anchor.stat()) and mounts(anchor)[0] == disk["mount"],
                            "Data parent changed.")
                    os.mkdir(leaf, mode=0o700, dir_fd=parent)
                    child = os.open(leaf, flags, dir_fd=parent)
                    os.close(parent)
                    parent = child
                    anchor = anchor / leaf
            finally:
                os.close(parent)
            require(storage(str(path), home) == ready, "New directory mount changed.")
        print("Data directory ready:", path, flush=True)
        qualify(candidate, state)
        idle(*roots)
        require(checkout(dest) == old and destination_tip(dest, old, branch) == release["base"],
                "Checkout or destination branch changed during validation; not activating.")
        require(path.is_dir() and storage(str(path), home, home_only=req.get("home_only", False)) == ready,
                "Data mount changed during validation.")
        guard = worktree.protected_worktree(dest, old, release, overrides) if old else nullcontext()
        with guard, site_guard(settings, state["settings"], state["site_digest"], state["changes"]):
            if old is None:
                subprocess.run(["mv", "-nT", "--", candidate, dest], check=True)
                require(not candidate.exists(), "A checkout appeared during deployment; not replacing it.")
            else:
                activate_upgrade(dest, old, release, *roots)
            require(git(dest, "rev-parse", "HEAD") == sha and git(dest, "branch", "--show-current") == branch,
                    "Final branch or commit verification failed; inspect the checkout.")
        if old and old["branch"] and old["branch"] != branch:
            try:
                idle(*roots)
                current = {"branch": branch, "sha": sha}
                require(checkout(dest) == current, "Final checkout changed before cleanup.")
                remove_previous_branch(dest, old, current)
            except (ValueError, OSError, subprocess.SubprocessError) as exc:
                raise ValueError(f"Switch verified, but old branch cleanup did not finish: {exc}. Inspect {dest}.") from exc
            print(f"Removed previous robot-local branch: {old['branch']}", flush=True)
        if old and worktree.changes(dest):
            print("Non-conflicting tracked edits remain on the robot. The verified release is the Git commit; "
                  "the working files also include those edits.", flush=True)
        print(f"VERIFIED {state['host']}  {dest}  {branch or '(detached)'}  {sha}\nSite: {settings}\nPython: {state['settings']['LEROBOT_PY']}\n"
              "Synthetic LeRobot round trip passed; this receipt does not verify physical teleoperation or motion.", flush=True)
        if req.get("apply_wrist") is True:
            try:
                configure_wrists(state, roots)
            except (ValueError, OSError, subprocess.SubprocessError) as exc:
                detail = f"command failed (exit {exc.returncode}); see above" if isinstance(exc, subprocess.CalledProcessError) else str(exc)
                raise ValueError(f"Software installed, but wrist setup failed: {detail}") from exc


def main():
    phase, req = sys.argv[1], json.loads(sys.argv[2])
    os.environ.update(GIT_OPTIONAL_LOCKS="0", GIT_TERMINAL_PROMPT="0", PYTHONDONTWRITEBYTECODE="1", LC_ALL="C.UTF-8", LANGUAGE="en")
    os.umask(0o077)
    if phase == "identity":
        print(json.dumps(identity(req)))
    elif phase == "id_hint":
        declared = {v for v in (site(Path.home() / SETTINGS)[0].get("ROBOT_ID"), factory_settings().get("ROBOT_ID")) if v}
        require(len(declared) <= 1, "Site and factory robot IDs disagree.")
        print(json.dumps(next(iter(declared), None)))
    elif phase == "presence":
        print(json.dumps(os.path.lexists(Path.home() / REPO)))
    elif phase == "teleop":
        try:
            check_teleop(req, sys.stdin.buffer.read(32769))
        except (ValueError, OSError, subprocess.SubprocessError) as exc:
            # Do not dump the entire inline Python program on an error.
            reason = (f"ROS probe exited with status {exc.returncode}." if isinstance(exc, subprocess.CalledProcessError)
                      else "ROS probe timed out." if isinstance(exc, subprocess.TimeoutExpired) else str(exc))
            sys.exit(f"Teleop inputs: NOT VERIFIED. {reason}")
    elif phase == "cameras":
        check_cameras(req)
    elif phase == "inspect":
        print(json.dumps(inspection(req)))
    elif phase == "prepare_host":
        prepare_host(req)
    elif phase == "disks":
        print(json.dumps(disk_choices(Path.home())))
    elif phase == "storage":
        try:
            disk = storage(req["path"], Path.home(), allow_create=req.get("create", False), home_only=req.get("home_only", False))
            require(not Path(disk["path"]).is_relative_to(absolute(req["base"])), "Do not store data inside Conda.")
            print(json.dumps({"disk": disk, "free_gib": shutil.disk_usage(disk["anchor"]).free // 1024**3}))
        except (ValueError, OSError, subprocess.SubprocessError) as exc:
            print(json.dumps({"error": str(exc)}))
    elif phase == "python":
        print(json.dumps(probe_python(req["path"])))
    elif phase == "plan":
        print(json.dumps(plan(req)))
    elif phase == "enroll":
        current = identity(req) if req["mode"] == "connect" else plan(req)
        require(current == req["approved"], "Target changed before key enrollment.")
        enroll(Path.home(), req["pub"])
    elif phase in ("stage", "apply", "unstage"):
        require(re.fullmatch(r"[0-9a-f]{32}", req["bundle_id"]), "Invalid bundle ID")
        path = Path.home() / (".collector-deploy-" + req["bundle_id"] + ".bundle")
        if phase == "stage":
            out = path.open("xb")
            try:
                with out:
                    shutil.copyfileobj(sys.stdin.buffer, out, length=1024*1024)
            except BaseException:
                path.unlink(missing_ok=True)
                raise
        elif phase == "unstage":
            path.unlink(missing_ok=True)
        else:
            fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
            with os.fdopen(fd, "rb") as stream:
                st = os.fstat(fd)
                require(stat.S_ISREG(st.st_mode) and st.st_uid == os.geteuid() and not st.st_mode & 0o077 and st.st_nlink == 1,
                        "Unsafe staged bundle.")
                path.unlink()  # Open fd survives; disconnects cannot strand the transferred bundle.
                apply_release(req, req["approved"], stream)
    else:
        raise ValueError("Unknown deployment stage.")


if __name__ == "__main__":
    try:
        main()
    except subprocess.CalledProcessError as exc:
        # Child diagnostics already travel over the same terminal. Do not print its argv again.
        sys.exit(exc.returncode or 1)
    except (ValueError, OSError, subprocess.SubprocessError) as exc:
        sys.exit(f"Deployment stopped: {exc}")
